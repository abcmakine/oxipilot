// SPDX-License-Identifier: BSD-3-Clause
//! `#[derive(Plain)]` for `oxi-plain` (ADR-0031, decision 4 as amended
//! 2026-11-20).
//!
//! Writes `impl oxi_plain::Field` (the field-wise conversion) and
//! `impl oxi_plain::Plain` (`Words = [u32; WORDS]`) for:
//!
//! - a struct with named fields, a tuple struct or a unit struct: the
//!   fields' images in declaration order, small fields packed into shared
//!   words (`oxi_plain::layout` has the rule; the positions are constants);
//! - an enum with unit, tuple or struct variants: a tag of as few bits as
//!   the variant count needs, the variant's declaration index, followed by
//!   the variant's fields laid out like a struct's after the tag. An
//!   unknown tag decodes to `None`. A fieldless enum whose discriminants
//!   are the declaration indices is written with `as` and read with one
//!   range check and a table load, not a jump table.
//!
//! The generated code writes to a `Sink` and reads from a `Source` word by
//! word, so the bus stores into and loads from its atomics directly.
//!
//! `Field::SCHEMA`, the shape fingerprint, is `struct` or `enum`, then per
//! variant its name, then per field its name (its index in a tuple) and
//! its type's own `SCHEMA`, in declaration order (`oxi_plain::schema`).
//!
//! Refused with a compile error: generic parameters (the word count of a
//! generic type is not a constant the array type can name on stable Rust),
//! `where` clauses, unions, enums without variants.
//!
//! The item is parsed from `proc_macro` token trees directly. The grammar
//! needed is small (attributes and visibility are skipped, a field's type is
//! copied as tokens up to the next top-level comma), and doing it by hand
//! keeps `syn`, `quote` and `proc-macro2` out of the dependency tree.
#![forbid(unsafe_code)]

use proc_macro::{Delimiter, Group, Spacing, TokenStream, TokenTree};

/// See the crate documentation.
#[proc_macro_derive(Plain)]
pub fn derive_plain(input: TokenStream) -> TokenStream {
    match parse(input).map(|item| generate(&item)) {
        Ok(code) => code
            .parse()
            .unwrap_or_else(|_| error("derive(Plain) produced invalid code")),
        Err(msg) => error(&msg),
    }
}

fn error(msg: &str) -> TokenStream {
    format!("::core::compile_error!({msg:?});")
        .parse()
        .unwrap_or_default()
}

/// The fields of a struct or of one variant.
enum Fields {
    Unit,
    /// Names and types.
    Named(Vec<(String, String)>),
    /// Types.
    Tuple(Vec<String>),
}

struct Variant {
    name: String,
    fields: Fields,
    /// The tokens after `=`, if the variant has an explicit discriminant.
    discriminant: Option<String>,
}

enum Item {
    Struct {
        name: String,
        fields: Fields,
    },
    Enum {
        name: String,
        variants: Vec<Variant>,
    },
}

fn parse(input: TokenStream) -> Result<Item, String> {
    let tokens: Vec<TokenTree> = input.into_iter().collect();
    let mut i = 0;
    skip_attributes_and_visibility(&tokens, &mut i);
    let kind = ident_at(&tokens, i).ok_or("derive(Plain): expected `struct` or `enum`")?;
    i += 1;
    let name = ident_at(&tokens, i).ok_or("derive(Plain): expected the type's name")?;
    i += 1;
    match tokens.get(i) {
        Some(TokenTree::Punct(p)) if p.as_char() == '<' => {
            return Err(format!(
                "derive(Plain): `{name}` has generic parameters; a generic type's word count \
                 cannot size an array on stable Rust. Implement `Field` by hand or make the \
                 message type concrete."
            ));
        }
        Some(TokenTree::Ident(w)) if w.to_string() == "where" => {
            return Err(format!("derive(Plain): `{name}` has a where clause"));
        }
        _ => {}
    }
    match kind.as_str() {
        "struct" => {
            let fields = match tokens.get(i) {
                Some(TokenTree::Group(g)) => fields_of(g)?,
                Some(TokenTree::Punct(p)) if p.as_char() == ';' => Fields::Unit,
                None => Fields::Unit,
                _ => return Err(format!("derive(Plain): cannot read the body of `{name}`")),
            };
            Ok(Item::Struct { name, fields })
        }
        "enum" => {
            let Some(TokenTree::Group(body)) = tokens.get(i) else {
                return Err(format!("derive(Plain): cannot read the body of `{name}`"));
            };
            let variants = variants_of(body)?;
            if variants.is_empty() {
                return Err(format!(
                    "derive(Plain): `{name}` has no variants, so no value to decode"
                ));
            }
            Ok(Item::Enum { name, variants })
        }
        "union" => Err(format!(
            "derive(Plain): `{name}` is a union; which field is live is not in the value"
        )),
        other => Err(format!("derive(Plain): unexpected `{other}`")),
    }
}

fn ident_at(tokens: &[TokenTree], i: usize) -> Option<String> {
    match tokens.get(i) {
        Some(TokenTree::Ident(id)) => Some(id.to_string()),
        _ => None,
    }
}

/// Skips `#[...]` attributes (doc comments arrive as these) and `pub`,
/// `pub(crate)`, `pub(in ...)`.
fn skip_attributes_and_visibility(tokens: &[TokenTree], i: &mut usize) {
    loop {
        match tokens.get(*i) {
            Some(TokenTree::Punct(p)) if p.as_char() == '#' => {
                *i += 1;
                if matches!(tokens.get(*i), Some(TokenTree::Punct(p)) if p.as_char() == '!') {
                    *i += 1;
                }
                *i += 1; // the [...] group
            }
            Some(TokenTree::Ident(id)) if id.to_string() == "pub" => {
                *i += 1;
                if matches!(tokens.get(*i), Some(TokenTree::Group(g)) if g.delimiter() == Delimiter::Parenthesis)
                {
                    *i += 1;
                }
            }
            _ => return,
        }
    }
}

/// Splits a group's tokens at commas that are not inside `<...>`.
/// (Parentheses, brackets and braces are already single token trees.)
fn split_top_level(group: &Group) -> Vec<Vec<TokenTree>> {
    let mut parts = vec![Vec::new()];
    let mut angle = 0usize;
    let mut previous_joint_minus = false;
    for t in group.stream() {
        let mut joint_minus = false;
        if let TokenTree::Punct(p) = &t {
            match p.as_char() {
                '<' => angle += 1,
                '>' if !previous_joint_minus => angle = angle.saturating_sub(1),
                ',' if angle == 0 => {
                    parts.push(Vec::new());
                    previous_joint_minus = false;
                    continue;
                }
                '-' => joint_minus = p.spacing() == Spacing::Joint,
                _ => {}
            }
        }
        previous_joint_minus = joint_minus;
        if let Some(last) = parts.last_mut() {
            last.push(t);
        }
    }
    parts.retain(|p| !p.is_empty());
    parts
}

fn tokens_to_string(tokens: &[TokenTree]) -> String {
    tokens.iter().cloned().collect::<TokenStream>().to_string()
}

fn fields_of(group: &Group) -> Result<Fields, String> {
    match group.delimiter() {
        Delimiter::Brace => {
            let mut named = Vec::new();
            for part in split_top_level(group) {
                let mut i = 0;
                skip_attributes_and_visibility(&part, &mut i);
                let name = ident_at(&part, i).ok_or("derive(Plain): expected a field name")?;
                i += 1;
                match part.get(i) {
                    Some(TokenTree::Punct(p)) if p.as_char() == ':' => i += 1,
                    _ => return Err(format!("derive(Plain): expected `:` after `{name}`")),
                }
                named.push((name, tokens_to_string(&part[i..])));
            }
            Ok(Fields::Named(named))
        }
        Delimiter::Parenthesis => {
            let mut types = Vec::new();
            for part in split_top_level(group) {
                let mut i = 0;
                skip_attributes_and_visibility(&part, &mut i);
                types.push(tokens_to_string(&part[i..]));
            }
            Ok(Fields::Tuple(types))
        }
        _ => Err("derive(Plain): unexpected field list".into()),
    }
}

fn variants_of(body: &Group) -> Result<Vec<Variant>, String> {
    let mut variants = Vec::new();
    for part in split_top_level(body) {
        let mut i = 0;
        skip_attributes_and_visibility(&part, &mut i);
        let name = ident_at(&part, i).ok_or("derive(Plain): expected a variant name")?;
        i += 1;
        let fields = match part.get(i) {
            Some(TokenTree::Group(g)) => {
                i += 1;
                fields_of(g)?
            }
            _ => Fields::Unit,
        };
        // The tag is the declaration index; an explicit discriminant only
        // decides whether `as` gives that index too.
        let discriminant = match part.get(i) {
            Some(TokenTree::Punct(p)) if p.as_char() == '=' => {
                Some(tokens_to_string(&part[i + 1..]))
            }
            _ => None,
        };
        variants.push(Variant {
            name,
            fields,
            discriminant,
        });
    }
    Ok(variants)
}

const FIELD: &str = "::oxi_plain::Field";
const L: &str = "::oxi_plain::layout";
const S: &str = "::oxi_plain::schema";

impl Fields {
    fn types(&self) -> Vec<&str> {
        match self {
            Fields::Unit => Vec::new(),
            Fields::Named(f) => f.iter().map(|(_, t)| t.as_str()).collect(),
            Fields::Tuple(t) => t.iter().map(String::as_str).collect(),
        }
    }

    /// The fields' shapes as an array expression.
    fn shapes(&self) -> String {
        let s: Vec<String> = self
            .types()
            .iter()
            .map(|t| format!("{L}::shape::<{t}>()"))
            .collect();
        format!("[{}]", s.join(", "))
    }

    /// `const AT: [usize; n]`, the fields' starting bits from bit `first`
    /// (a constant expression of type `usize`).
    fn starts(&self, first: &str) -> String {
        format!(
            "const AT: [usize; {}] = {L}::starts({first}, {});",
            self.types().len(),
            self.shapes()
        )
    }

    /// The bit after the last field, as a constant expression.
    fn end(&self, first: &str) -> String {
        format!("{L}::end({first}, &{})", self.shapes())
    }

    /// Statements extending the fingerprint `h` by each field's name (its
    /// index for a tuple) and its type's fingerprint, in order.
    fn schema(&self) -> String {
        let mut s = String::new();
        let names: Vec<String> = match self {
            Fields::Unit => Vec::new(),
            Fields::Named(f) => f.iter().map(|(n, _)| n.clone()).collect(),
            Fields::Tuple(t) => (0..t.len()).map(|i| i.to_string()).collect(),
        };
        for (n, t) in names.iter().zip(self.types()) {
            s.push_str(&format!(
                "let h = {S}::text(h, {n:?}); let h = {S}::mix(h, <{t} as {FIELD}>::SCHEMA);"
            ));
        }
        s
    }

    /// The width if the list is small as a whole, else 0.
    fn packed(&self, first: &str) -> String {
        format!("{L}::packed({first}, &{})", self.shapes())
    }

    /// A pattern binding the fields to `f0, f1, ...` (by reference when
    /// matched through `&self`), after `path`; also the expression that
    /// builds the value from them.
    fn pattern(&self, path: &str) -> String {
        match self {
            Fields::Unit => path.to_string(),
            Fields::Named(f) => {
                let b: Vec<String> = f
                    .iter()
                    .enumerate()
                    .map(|(i, (n, _))| format!("{n}: f{i}"))
                    .collect();
                format!("{path} {{ {} }}", b.join(", "))
            }
            Fields::Tuple(t) => {
                let b: Vec<String> = (0..t.len()).map(|i| format!("f{i}")).collect();
                format!("{path}({})", b.join(", "))
            }
        }
    }

    /// Statements adding `f0, f1, ...` (references) to packer `p`.
    fn put(&self) -> String {
        let mut s = String::new();
        for i in 0..self.types().len() {
            s.push_str(&format!("p.field(dst, f{i}, AT[{i}]);"));
        }
        s
    }

    /// Statements reading `f0, f1, ...` through unpacker `r` (returning
    /// `None` from the function on an invalid field).
    fn get(&self) -> String {
        let mut s = String::new();
        for (i, t) in self.types().iter().enumerate() {
            s.push_str(&format!(
                "let f{i}: {t} = r.field::<OxiPlainIo, {t}>(src, AT[{i}])?;"
            ));
        }
        s
    }

    /// The packed form of `f0, f1, ...` (references), or'ed onto `base`.
    fn pack(&self, base: &str) -> String {
        let mut s = base.to_string();
        for i in 0..self.types().len() {
            s.push_str(&format!(" | {L}::shifted({FIELD}::pack(f{i}), AT[{i}])"));
        }
        s
    }

    /// Statements unpacking `f0, f1, ...` from `bits`.
    fn unpack(&self) -> String {
        let mut s = String::new();
        for (i, t) in self.types().iter().enumerate() {
            s.push_str(&format!(
                "let f{i}: {t} = <{t} as {FIELD}>::unpack({L}::bits_at(bits, AT[{i}], <{t} as {FIELD}>::BITS))?;"
            ));
        }
        s
    }
}

/// The four methods and two constants of a `Field` impl.
struct Body {
    words: String,
    schema: String,
    bits: String,
    put: String,
    get: String,
    pack: String,
    unpack: String,
}

fn struct_body(name: &str, fields: &Fields) -> Body {
    let pattern = fields.pattern(name);
    let at = fields.starts("0usize");
    Body {
        words: format!("{L}::words({})", fields.end("0usize")),
        schema: format!(
            "{{ let h = {S}::named(\"struct\"); {} h }}",
            fields.schema()
        ),
        bits: fields.packed("0usize"),
        put: format!(
            "{at} let {pattern} = self; let mut p = {L}::Packer::new(at); {} p.finish(dst);",
            fields.put()
        ),
        get: format!(
            "{at} let mut r = {L}::Unpacker::new(at); {} r.finish()?; ::core::option::Option::Some({pattern})",
            fields.get()
        ),
        pack: format!("{at} let {pattern} = self; {}", fields.pack("0u32")),
        unpack: format!(
            "{at} {} ::core::option::Option::Some({pattern})",
            fields.unpack()
        ),
    }
}

/// An enum whose `as` cast is the declaration index: no fields anywhere,
/// and every explicit discriminant equal to its index.
fn tag_is_cast(variants: &[Variant]) -> bool {
    variants.iter().enumerate().all(|(i, v)| {
        matches!(v.fields, Fields::Unit)
            && v.discriminant
                .as_ref()
                .is_none_or(|d| d.trim() == i.to_string())
    })
}

fn enum_body(name: &str, variants: &[Variant]) -> Body {
    let tag = format!(
        "const TAG: u32 = {L}::tag_bits({}); const FIRST: usize = TAG as usize;",
        variants.len()
    );
    let mut words = String::from("0usize");
    let mut packed = Vec::new();
    let mut put_arms = String::new();
    let mut get_arms = String::new();
    let mut pack_arms = String::new();
    let mut unpack_arms = String::new();
    let mut schema = format!("let h = {S}::named(\"enum\");");
    for (index, v) in variants.iter().enumerate() {
        let f = &v.fields;
        schema.push_str(&format!(
            "let h = {S}::text(h, {:?}); {}",
            v.name,
            f.schema()
        ));
        let first = format!("({L}::tag_bits({}) as usize)", variants.len());
        words = format!("{L}::max({words}, {L}::words({}))", f.end(&first));
        packed.push(f.packed(&first));
        let pattern = f.pattern(&format!("{name}::{}", v.name));
        let at = f.starts("FIRST");
        put_arms.push_str(&format!(
            "{pattern} => {{ {at} p.raw(dst, 0, {index}u32); {} }}",
            f.put()
        ));
        get_arms.push_str(&format!("{index}u32 => {{ {at} {} {pattern} }}", f.get()));
        pack_arms.push_str(&format!(
            "{pattern} => {{ {at} {} }}",
            f.pack(&format!("{index}u32"))
        ));
        unpack_arms.push_str(&format!(
            "{index}u32 => {{ {at} const END: usize = {}; if !{L}::clear_from(bits, END) {{ return ::core::option::Option::None; }} {} ::core::option::Option::Some({pattern}) }}",
            f.end("FIRST"),
            f.unpack()
        ));
    }
    let cast = tag_is_cast(variants);
    let (put, pack) = if cast {
        (
            format!(
                "{tag} let mut p = {L}::Packer::new(at); p.raw(dst, 0, *self as u32); p.finish(dst);"
            ),
            "*self as u32".to_string(),
        )
    } else {
        (
            format!(
                "{tag} let mut p = {L}::Packer::new(at); match self {{ {put_arms} }} p.finish(dst);"
            ),
            format!("{tag} match self {{ {pack_arms} }}"),
        )
    };
    let (get, unpack) = if cast {
        // The tag is the discriminant: one range check and a load from a
        // table of the values, no jump table.
        let all: Vec<String> = variants
            .iter()
            .map(|v| format!("{name}::{}", v.name))
            .collect();
        let table = format!(
            "const ALL: [{name}; {}] = [{}];",
            variants.len(),
            all.join(", ")
        );
        (
            format!(
                "{tag} {table} let mut r = {L}::Unpacker::new(at); \
                 let v = *ALL.get(r.raw(src, 0, TAG)? as usize)?; \
                 r.finish()?; ::core::option::Option::Some(v)"
            ),
            format!("{tag} {table} ALL.get(bits as usize).copied()"),
        )
    } else {
        (
            format!(
                "{tag} let mut r = {L}::Unpacker::new(at); \
                 let v = match r.raw(src, 0, TAG)? {{ {get_arms} _ => return ::core::option::Option::None, }}; \
                 r.finish()?; ::core::option::Option::Some(v)"
            ),
            format!(
                "{tag} match bits & {L}::mask(TAG) {{ {unpack_arms} _ => ::core::option::Option::None, }}"
            ),
        )
    };
    Body {
        words,
        schema: format!("{{ {schema} h }}"),
        bits: format!("{L}::all_or_none(&[{}])", packed.join(", ")),
        put,
        get,
        pack,
        unpack,
    }
}

fn generate(item: &Item) -> String {
    let (name, b) = match item {
        Item::Struct { name, fields } => (name, struct_body(name, fields)),
        Item::Enum { name, variants } => (name, enum_body(name, variants)),
    };
    let Body {
        words,
        schema,
        bits,
        put,
        get,
        pack,
        unpack,
    } = b;
    format!(
        "#[automatically_derived]
        #[allow(unused_variables, unused_mut, dead_code, non_upper_case_globals, clippy::all, clippy::pedantic)]
        impl {FIELD} for {name} {{
            const WORDS: usize = {words};
            const BITS: u32 = {bits};
            const SCHEMA: u64 = {schema};
            #[inline(always)]
            fn put<OxiPlainIo: ::oxi_plain::Sink + ?::core::marker::Sized>(&self, dst: &mut OxiPlainIo, at: usize) {{ {put} }}
            #[inline(always)]
            fn get<OxiPlainIo: ::oxi_plain::Source + ?::core::marker::Sized>(src: &OxiPlainIo, at: usize) -> ::core::option::Option<Self> {{ {get} }}
            #[inline(always)]
            fn pack(&self) -> u32 {{ {pack} }}
            #[inline(always)]
            fn unpack(bits: u32) -> ::core::option::Option<Self> {{
                if <Self as {FIELD}>::BITS == 0 {{ return ::core::option::Option::None; }}
                {unpack}
            }}
        }}
        #[automatically_derived]
        impl ::oxi_plain::Plain for {name} {{
            type Words = [u32; <{name} as {FIELD}>::WORDS];
        }}"
    )
}
