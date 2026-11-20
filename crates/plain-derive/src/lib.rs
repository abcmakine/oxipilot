// SPDX-License-Identifier: Apache-2.0
//! `#[derive(Plain)]` for `oxi-plain` (ADR-0031, decision 4 as amended
//! 2026-11-20).
//!
//! Writes `impl oxi_plain::Field` (the field-wise conversion) and
//! `impl oxi_plain::Plain` (`Words = [u32; WORDS]`) for:
//!
//! - a struct with named fields, a tuple struct or a unit struct: the
//!   fields' images in declaration order;
//! - an enum with unit, tuple or struct variants: one tag word, the
//!   variant's declaration index, followed by the payload of the largest
//!   variant (a shorter variant leaves the rest zero and ignores it when
//!   read). An unknown tag decodes to `None`.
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

enum Item {
    Struct {
        name: String,
        fields: Fields,
    },
    Enum {
        name: String,
        variants: Vec<(String, Fields)>,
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

fn variants_of(body: &Group) -> Result<Vec<(String, Fields)>, String> {
    let mut variants = Vec::new();
    for part in split_top_level(body) {
        let mut i = 0;
        skip_attributes_and_visibility(&part, &mut i);
        let name = ident_at(&part, i).ok_or("derive(Plain): expected a variant name")?;
        i += 1;
        // An explicit discriminant (`= 3`) does not matter: the tag is the
        // declaration index.
        let fields = match part.get(i) {
            Some(TokenTree::Group(g)) => fields_of(g)?,
            _ => Fields::Unit,
        };
        variants.push((name, fields));
    }
    Ok(variants)
}

const FIELD: &str = "::oxi_plain::Field";

fn words_of(ty: &str) -> String {
    format!("<{ty} as {FIELD}>::WORDS")
}

impl Fields {
    fn types(&self) -> Vec<&str> {
        match self {
            Fields::Unit => Vec::new(),
            Fields::Named(f) => f.iter().map(|(_, t)| t.as_str()).collect(),
            Fields::Tuple(t) => t.iter().map(String::as_str).collect(),
        }
    }

    /// The sum of the field word counts, as a constant expression.
    fn words(&self) -> String {
        let mut s = String::from("0usize");
        for t in self.types() {
            s.push_str(" + ");
            s.push_str(&words_of(t));
        }
        s
    }

    /// A pattern binding the fields to `f0, f1, ...` (by reference when
    /// matched through `&self`), after `path`.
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

    /// Each field's word offset from `start`, as constant expressions (the
    /// compiler folds them; no run-time offset arithmetic, no overflow
    /// check).
    fn offsets(&self, start: &str) -> Vec<String> {
        let mut at = format!("{start}usize");
        let mut out = Vec::new();
        for t in self.types() {
            out.push(format!("({at})"));
            at = format!("{at} + {}", words_of(t));
        }
        out
    }

    /// Statements writing `f0, f1, ...` (references) from word `start` on.
    fn put(&self, start: &str) -> String {
        let mut s = String::new();
        for (i, (t, at)) in self.types().iter().zip(self.offsets(start)).enumerate() {
            s.push_str(&format!("::oxi_plain::put_at::<{t}>(f{i}, dst, {at});"));
        }
        s
    }

    /// Statements reading `f0, f1, ...` from word `start` on (returning
    /// `None` from the function on an invalid field).
    fn get(&self, start: &str) -> String {
        let mut s = String::new();
        for (i, (t, at)) in self.types().iter().zip(self.offsets(start)).enumerate() {
            s.push_str(&format!(
                "let f{i}: {t} = ::oxi_plain::get_at::<{t}>(src, {at})?;"
            ));
        }
        s
    }
}

fn generate(item: &Item) -> String {
    let (name, words, put, get) = match item {
        Item::Struct { name, fields } => {
            let pattern = fields.pattern(name);
            (
                name,
                fields.words(),
                format!("let {pattern} = self; {}", fields.put("0")),
                format!(
                    "{} ::core::option::Option::Some({pattern})",
                    fields.get("0")
                ),
            )
        }
        Item::Enum { name, variants } => {
            let mut payload = String::from("0usize");
            let mut put_arms = String::new();
            let mut get_arms = String::new();
            for (tag, (variant, fields)) in variants.iter().enumerate() {
                payload = format!("::oxi_plain::max({payload}, {})", fields.words());
                let pattern = fields.pattern(&format!("{name}::{variant}"));
                put_arms.push_str(&format!(
                    "{pattern} => {{ ::oxi_plain::put_at::<u32>(&{tag}u32, dst, 0); {} }}",
                    fields.put("1")
                ));
                get_arms.push_str(&format!(
                    "{tag}u32 => {{ {} ::core::option::Option::Some({pattern}) }}",
                    fields.get("1")
                ));
            }
            (
                name,
                format!("1usize + {payload}"),
                format!("match self {{ {put_arms} }}"),
                format!(
                    "match ::oxi_plain::get_at::<u32>(src, 0)? {{ {get_arms} _ => ::core::option::Option::None, }}"
                ),
            )
        }
    };
    format!(
        "#[automatically_derived]
        impl {FIELD} for {name} {{
            const WORDS: usize = {words};
            #[inline(always)]
            #[allow(unused_variables, unused_mut, clippy::let_unit_value)]
            fn put(&self, dst: &mut [u32]) {{ {put} }}
            #[inline(always)]
            #[allow(unused_variables, unused_mut, clippy::let_unit_value)]
            fn get(src: &[u32]) -> ::core::option::Option<Self> {{ {get} }}
        }}
        #[automatically_derived]
        impl ::oxi_plain::Plain for {name} {{
            type Words = [u32; <{name} as {FIELD}>::WORDS];
        }}"
    )
}
