// SPDX-License-Identifier: BSD-3-Clause
//! Control-step machine-code gate (ADR-0026).
//!
//! Reads the disassembly of the release firmware (`llvm-objdump -d -C`),
//! takes every function reachable from the control interrupt handler by
//! direct calls and tail branches, and compares, per function and in
//! total, the instruction count and the out-of-line callees against a
//! committed baseline. A driver or feature that is switched off must not
//! change what the step runs; when an unrelated change moves an inlining
//! decision, a call appears here or a function grows, and the gate says
//! which one.
//!
//! Cold paths (panics, bounds-check failures, formatting) are recorded as
//! callees but not followed: they do not run on a normal step, and their
//! code changes with every message in the binary.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt::Write as _;

/// One function of the disassembly.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Function {
    /// Normalised name ([`normalize`]).
    pub name: String,
    /// Start address.
    pub addr: u64,
    /// Instructions (literal-pool data excluded).
    pub insns: u32,
    /// Bytes of code and literal pools.
    pub bytes: u32,
    /// Targets of direct calls and branches, with the instruction kind.
    pub branches: Vec<(u64, BranchKind)>,
    /// Calls and jumps through a register (`blx rN`, `bx rN` but `lr`).
    pub indirect: u32,
}

/// What a branch instruction is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BranchKind {
    /// `bl` / `blx` to a symbol: always a call.
    Call,
    /// `b`, `b<cond>`, `cbz`, `cbnz`: a call only when it leaves the function
    /// (a tail call).
    Jump,
}

/// A parsed disassembly: functions in address order.
#[derive(Debug, Default)]
pub struct Program {
    /// Functions sorted by address.
    pub funcs: Vec<Function>,
}

/// What `rust-lld` fills the gaps between Thumb functions with; it
/// disassembles as a `bmi` into the previous function.
const PADDING: &str = "d4d4";

/// The callee name every cold path is counted under: which panic stub a
/// call lands in is up to function merging, the number of exits is not.
pub const COLD: &str = "(cold path)";

const CONDITIONS: [&str; 17] = [
    "eq", "ne", "cs", "hs", "cc", "lo", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le",
    "al",
];

fn is_jump(m: &str) -> bool {
    if m == "b" || m == "cbz" || m == "cbnz" {
        return true;
    }
    m.strip_prefix('b').is_some_and(|c| CONDITIONS.contains(&c))
}

/// The first `0x...` number of an operand string.
fn target_of(ops: &str) -> Option<u64> {
    let tok = ops.split_whitespace().next()?;
    u64::from_str_radix(tok.strip_prefix("0x")?, 16).ok()
}

fn is_register(ops: &str) -> bool {
    let r = ops.trim();
    (r.starts_with('r') && r[1..].chars().all(|c| c.is_ascii_digit()) && r.len() > 1)
        || matches!(r, "ip" | "sp" | "lr" | "pc" | "r12")
}

impl Program {
    /// Parses `llvm-objdump -d -C` output (raw instruction bytes shown).
    #[must_use]
    pub fn parse(dis: &str) -> Self {
        let mut funcs: Vec<Function> = Vec::new();
        for line in dis.lines() {
            if let Some((addr, name)) = header(line) {
                funcs.push(Function {
                    name: normalize(name),
                    addr,
                    insns: 0,
                    bytes: 0,
                    branches: Vec::new(),
                    indirect: 0,
                });
                continue;
            }
            let Some(f) = funcs.last_mut() else { continue };
            let Some((raw, mnemonic, ops)) = instruction(line) else {
                continue;
            };
            let hex: String = raw.chars().filter(char::is_ascii_hexdigit).collect();
            if hex == PADDING {
                continue; // the linker's fill between functions, not code
            }
            #[allow(clippy::cast_possible_truncation, reason = "a few bytes")]
            let n = (hex.len() / 2) as u32;
            f.bytes += n;
            if mnemonic.starts_with('.') {
                continue; // literal pool data
            }
            f.insns += 1;
            let m = mnemonic
                .strip_suffix(".w")
                .or_else(|| mnemonic.strip_suffix(".n"))
                .unwrap_or(mnemonic);
            if m == "bl" || m == "blx" {
                if is_register(ops) {
                    f.indirect += 1;
                } else if let Some(t) = target_of(ops) {
                    f.branches.push((t, BranchKind::Call));
                }
            } else if m == "bx" {
                if ops.trim() != "lr" {
                    f.indirect += 1;
                }
            } else if is_jump(m) {
                let t = if m.starts_with("cb") {
                    ops.split(',').nth(1).and_then(target_of)
                } else {
                    target_of(ops)
                };
                if let Some(t) = t {
                    f.branches.push((t, BranchKind::Jump));
                }
            }
        }
        funcs.sort_by_key(|f| f.addr);
        Self { funcs }
    }

    /// Index of the function that holds `addr`.
    fn containing(&self, addr: u64) -> Option<usize> {
        let i = self.funcs.partition_point(|f| f.addr <= addr);
        i.checked_sub(1)
    }

    /// Out-of-line callees of function `i`: indices, one per call site.
    fn callees(&self, i: usize) -> Vec<usize> {
        let Some(f) = self.funcs.get(i) else {
            return Vec::new();
        };
        f.branches
            .iter()
            .filter_map(|&(t, kind)| {
                let j = self.containing(t)?;
                (kind == BranchKind::Call || j != i).then_some(j)
            })
            .collect()
    }

    /// The code reachable from the functions named `root`.
    #[must_use]
    pub fn reachable(&self, root: &str) -> Option<Summary> {
        let mut queue: VecDeque<usize> = self
            .funcs
            .iter()
            .enumerate()
            .filter(|(_, f)| f.name == root)
            .map(|(i, _)| i)
            .collect();
        if queue.is_empty() {
            return None;
        }
        let mut seen: BTreeSet<usize> = queue.iter().copied().collect();
        let mut s = Summary {
            root: root.to_string(),
            ..Summary::default()
        };
        while let Some(i) = queue.pop_front() {
            let f = &self.funcs[i];
            let row = s.funcs.entry(f.name.clone()).or_default();
            row.insns += f.insns;
            row.bytes += f.bytes;
            row.indirect += f.indirect;
            for j in self.callees(i) {
                let callee = &self.funcs[j];
                let cold = is_cold(&callee.name);
                let to = if cold { COLD } else { callee.name.as_str() };
                *s.calls.entry((f.name.clone(), to.to_string())).or_default() += 1;
                if cold {
                    s.cold.insert(callee.name.clone());
                } else if seen.insert(j) {
                    queue.push_back(j);
                }
            }
        }
        Some(s)
    }
}

/// `0800043c <TIM6_DAC>:` → address and raw name.
fn header(line: &str) -> Option<(u64, &str)> {
    let (addr, rest) = line.split_once(' ')?;
    let name = rest.strip_prefix('<')?.strip_suffix(">:")?;
    Some((u64::from_str_radix(addr, 16).ok()?, name))
}

/// ` 800043c: b5f0  \tpush\t{r4, lr}` → raw bytes, mnemonic, operands.
fn instruction(line: &str) -> Option<(&str, &str, &str)> {
    // An address of eight hex digits has no leading space (the K3's DDR,
    // `a2126ab8:`); a function's header line has none either, but its
    // `<name>` keeps it from parsing as an address.
    let line = line.trim_start();
    let (addr, rest) = line.split_once(':')?;
    if addr.is_empty() || !addr.chars().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let mut parts = rest.split('\t');
    let raw = parts.next()?;
    let mnemonic = parts.next()?.trim();
    if mnemonic.is_empty() {
        return None;
    }
    let ops = parts.next().unwrap_or("");
    Some((raw, mnemonic, ops))
}

/// Functions that only run on a failure path; recorded, not followed.
#[must_use]
pub fn is_cold(name: &str) -> bool {
    name.contains("panic")
        || name.ends_with("_fail")
        || name.ends_with("unwrap_failed")
        || name.ends_with("expect_failed")
        || name.starts_with("core::fmt::")
        || name.contains("rust_begin_unwind")
}

/// A stable name: symbol hash removed, legacy escapes decoded, the
/// machine outliner's numbered fragments folded into one row.
#[must_use]
pub fn normalize(raw: &str) -> String {
    if raw.starts_with("OUTLINED_FUNCTION_") {
        return "OUTLINED_FUNCTION_*".to_string();
    }
    let mut s = String::with_capacity(raw.len());
    let b = raw.as_bytes();
    let mut i = 0;
    while i < b.len() {
        // `::h` + 16 hex digits at the end of a path segment.
        if raw[i..].starts_with("::h")
            && b.len() >= i + 19
            && b[i + 3..i + 19].iter().all(u8::is_ascii_hexdigit)
            && b.get(i + 19).is_none_or(|c| !c.is_ascii_alphanumeric())
        {
            i += 19;
            continue;
        }
        if b[i] == b'$'
            && let Some(end) = raw[i + 1..].find('$')
        {
            let esc = &raw[i + 1..i + 1 + end];
            let rep = match esc {
                "LT" => Some('<'),
                "GT" => Some('>'),
                "RF" => Some('&'),
                "BP" => Some('*'),
                "C" => Some(','),
                "LP" => Some('('),
                "RP" => Some(')'),
                "SP" => Some('@'),
                _ => esc
                    .strip_prefix('u')
                    .and_then(|h| u32::from_str_radix(h, 16).ok())
                    .and_then(char::from_u32),
            };
            if let Some(c) = rep {
                s.push(c);
                i += end + 2;
                continue;
            }
        }
        if raw[i..].starts_with("..") {
            s.push_str("::");
            i += 2;
            continue;
        }
        s.push(char::from(b[i]));
        i += 1;
    }
    match s.strip_prefix("_<") {
        Some(rest) => format!("<{rest}"),
        None => s,
    }
}

/// One row of the reachable set (all instances of one normalised name).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Row {
    /// Instructions.
    pub insns: u32,
    /// Bytes, literal pools included.
    pub bytes: u32,
    /// Indirect call or jump sites.
    pub indirect: u32,
}

/// The code reachable from the root, by normalised name.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Summary {
    /// Root function name.
    pub root: String,
    /// Reachable functions.
    pub funcs: BTreeMap<String, Row>,
    /// Call sites per (caller, callee); cold callees count as [`COLD`].
    pub calls: BTreeMap<(String, String), u32>,
    /// Cold callees by name (not followed; not in the baseline file).
    pub cold: BTreeSet<String>,
}

impl Summary {
    /// Total instructions and bytes of the reachable set.
    #[must_use]
    pub fn total(&self) -> (u32, u32) {
        self.funcs
            .values()
            .fold((0, 0), |(i, b), r| (i + r.insns, b + r.bytes))
    }

    /// Call sites per callee summed over all callers.
    fn sites_of(&self, callee: &str) -> u32 {
        self.calls
            .iter()
            .filter(|((_, c), _)| c == callee)
            .map(|(_, n)| n)
            .sum()
    }

    /// The baseline file text.
    #[must_use]
    pub fn render(&self, header: &str) -> String {
        let mut out = String::new();
        for l in header.lines() {
            let _ = writeln!(out, "# {l}");
        }
        let (i, b) = self.total();
        let _ = writeln!(out, "root\t{}", self.root);
        let _ = writeln!(
            out,
            "# total\t{i} insns\t{b} bytes\t{} functions",
            self.funcs.len()
        );
        let _ = writeln!(out, "# fn\tinsns\tbytes\tindirect\tname");
        for (name, r) in &self.funcs {
            let _ = writeln!(out, "fn\t{}\t{}\t{}\t{name}", r.insns, r.bytes, r.indirect);
        }
        let _ = writeln!(out, "# call\tsites\tcaller\tcallee");
        for ((from, to), n) in &self.calls {
            let _ = writeln!(out, "call\t{n}\t{from}\t{to}");
        }
        out
    }

    /// Reads a baseline file written by [`Self::render`].
    ///
    /// # Errors
    /// A line that is neither a comment nor a known record.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut s = Self::default();
        for (k, line) in text.lines().enumerate() {
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let f: Vec<&str> = line.split('\t').collect();
            let num = |x: &str| {
                x.parse::<u32>()
                    .map_err(|_| format!("line {}: bad number {x:?}", k + 1))
            };
            match f.as_slice() {
                ["root", name] => s.root = (*name).to_string(),
                ["fn", insns, bytes, indirect, name] => {
                    let row = Row {
                        insns: num(insns)?,
                        bytes: num(bytes)?,
                        indirect: num(indirect)?,
                    };
                    s.funcs.insert((*name).to_string(), row);
                }
                ["call", n, from, to] => {
                    s.calls
                        .insert(((*from).to_string(), (*to).to_string()), num(n)?);
                }
                _ => return Err(format!("line {}: unknown record {line:?}", k + 1)),
            }
        }
        if s.root.is_empty() {
            return Err("no root line".to_string());
        }
        Ok(s)
    }
}

/// How much a function may grow before the gate fails.
#[derive(Debug, Clone, Copy)]
pub struct Tolerance {
    /// Per function: percent of its baseline instructions.
    pub fn_pct: u32,
    /// Per function: at least this many instructions.
    pub fn_abs: u32,
    /// Whole reachable set: percent of the baseline total.
    pub total_pct: u32,
}

impl Default for Tolerance {
    fn default() -> Self {
        Self {
            fn_pct: 2,
            fn_abs: 8,
            total_pct: 1,
        }
    }
}

/// Result of a comparison.
#[derive(Debug, Default)]
pub struct Report {
    /// Lines that fail the gate.
    pub failures: Vec<String>,
    /// Lines that pass but mean the baseline could be tightened.
    pub notes: Vec<String>,
}

fn pct(from: u32, to: u32) -> String {
    if from == 0 {
        return "new".to_string();
    }
    let d = (i64::from(to) - i64::from(from)) * 1000 / i64::from(from);
    format!("{:+}.{}%", d / 10, (d % 10).abs())
}

/// Compares `cur` against `base`.
#[must_use]
pub fn compare(base: &Summary, cur: &Summary, tol: Tolerance) -> Report {
    let mut r = Report::default();
    if base.root != cur.root {
        r.failures.push(format!(
            "root differs: baseline {} now {}",
            base.root, cur.root
        ));
    }
    let allowed = |b: u32, p: u32, abs: u32| (b * p / 100).max(abs);
    for (name, c) in &cur.funcs {
        match base.funcs.get(name) {
            None => {
                let callers: Vec<&str> = cur
                    .calls
                    .keys()
                    .filter(|(_, to)| to == name)
                    .map(|(from, _)| from.as_str())
                    .collect();
                r.failures.push(format!(
                    "NEW FUNCTION  {name}: {} insns, {} B, called from {}",
                    c.insns,
                    c.bytes,
                    callers.join(", ")
                ));
            }
            Some(b) => {
                if c.insns > b.insns + allowed(b.insns, tol.fn_pct, tol.fn_abs) {
                    r.failures.push(format!(
                        "GREW          {name}: {} -> {} insns ({}), {} -> {} B",
                        b.insns,
                        c.insns,
                        pct(b.insns, c.insns),
                        b.bytes,
                        c.bytes
                    ));
                } else if c.insns + allowed(b.insns, tol.fn_pct, tol.fn_abs) < b.insns {
                    r.notes.push(format!(
                        "shrank        {name}: {} -> {} insns ({})",
                        b.insns,
                        c.insns,
                        pct(b.insns, c.insns)
                    ));
                }
                if c.indirect > b.indirect {
                    r.failures.push(format!(
                        "MORE INDIRECT {name}: {} -> {} register calls",
                        b.indirect, c.indirect
                    ));
                }
            }
        }
    }
    for (name, b) in &base.funcs {
        if !cur.funcs.contains_key(name) {
            r.notes
                .push(format!("gone          {name} ({} insns)", b.insns));
        }
    }
    for ((from, to), &n) in &cur.calls {
        let was = base
            .calls
            .get(&(from.clone(), to.clone()))
            .copied()
            .unwrap_or(0);
        if n > was {
            let what = if was == 0 {
                "NEW CALL     "
            } else {
                "MORE CALLS   "
            };
            r.failures.push(format!(
                "{what} {from} -> {to}: {was} -> {n} sites ({} in all now)",
                cur.sites_of(to)
            ));
        }
    }
    for ((from, to), &was) in &base.calls {
        let n = cur
            .calls
            .get(&(from.clone(), to.clone()))
            .copied()
            .unwrap_or(0);
        if n < was {
            r.notes
                .push(format!("fewer calls   {from} -> {to}: {was} -> {n} sites"));
        }
    }
    let (bt, bb) = base.total();
    let (ct, cb) = cur.total();
    if ct > bt + bt * tol.total_pct / 100 {
        r.failures.push(format!(
            "TOTAL GREW    {bt} -> {ct} insns ({}), {bb} -> {cb} B",
            pct(bt, ct)
        ));
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    const DIS: &str = "
firmware:\tfile format elf32-littlearm

Disassembly of section .text:

08000100 <TIM6_DAC>:
 8000100: b5f0         \tpush\t{r4, r5, r6, r7, lr}
 8000102: f000 f805    \tbl\t0x8000114 <platform_embassy::dshot::frame::h043658a0e1513239> @ imm = #0xa
 8000106: d001         \tbeq\t0x800010c <TIM6_DAC+0xc> @ imm = #0x2
 8000108: 4788         \tblx\tr1
 800010a: f000 f80d    \tbl\t0x8000128 <OUTLINED_FUNCTION_17> @ imm = #0x1a
 800010e: bdf0         \tpop\t{r4, r5, r6, r7, pc}
 8000110: 38 6b 00 20  \t.word\t0x20006b38

08000114 <platform_embassy::dshot::frame::h043658a0e1513239>:
 8000114: b510         \tpush\t{r4, lr}
 8000116: b108         \tcbz\tr0, 0x800011c <platform_embassy::dshot::frame::h043658a0e1513239+0x8> @ imm = #0x2
 8000118: f000 b80a    \tb.w\t0x8000130 <core::panicking::panic::h0123456789abcdef> @ imm = #0x14
 800011c: f000 f804    \tbl\t0x8000128 <OUTLINED_FUNCTION_17> @ imm = #0x8
 8000120: bd10         \tpop\t{r4, pc}

08000128 <OUTLINED_FUNCTION_17>:
 8000128: 4770         \tbx\tlr

08000130 <core::panicking::panic::h0123456789abcdef>:
 8000130: f000 f802    \tbl\t0x8000138 <unrelated>

08000138 <unrelated>:
 8000138: 4770         \tbx\tlr
";

    #[test]
    fn reads_an_arm_mode_disassembly_at_eight_digit_addresses() {
        let dis = "
a2126ab8 <firmware::control_irq::hac07d4b4973f03d2>:
a2126ab8: e92d4ff8     	push	{r3, r4, r5, r6, r7, r8, r9, r10, r11, lr}
a2126abc: eb000001     	bl	0xa2126ac8 <firmware::step::h0123456789abcdef>
a2126ac0: e8bd8ff8     	pop	{r3, r4, r5, r6, r7, r8, r9, r10, r11, pc}
a2126ac4: 68 79 12 a2  	.word	0xa2127968

a2126ac8 <firmware::step::h0123456789abcdef>:
a2126ac8: e12fff1e     	bx	lr
";
        let p = Program::parse(dis);
        assert_eq!(p.funcs[0].name, "firmware::control_irq");
        assert_eq!(p.funcs[0].insns, 3, "the .word is data");
        assert_eq!(p.funcs[0].bytes, 16);
        assert_eq!(p.funcs[1].insns, 1);
    }

    #[test]
    fn counts_instructions_and_literal_bytes_apart() {
        let p = Program::parse(DIS);
        let f = &p.funcs[0];
        assert_eq!(f.name, "TIM6_DAC");
        assert_eq!(f.insns, 6, "the .word is data");
        assert_eq!(f.bytes, 2 + 4 + 2 + 2 + 4 + 2 + 4);
        assert_eq!(f.indirect, 1);
    }

    #[test]
    fn follows_calls_and_tail_branches_but_not_cold_paths() {
        let s = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let names: Vec<&str> = s.funcs.keys().map(String::as_str).collect();
        assert_eq!(
            names,
            [
                "OUTLINED_FUNCTION_*",
                "TIM6_DAC",
                "platform_embassy::dshot::frame"
            ]
        );
        assert!(s.cold.contains("core::panicking::panic"));
        assert!(!s.funcs.contains_key("unrelated"), "behind a panic");
        let tail = (
            "platform_embassy::dshot::frame".to_string(),
            COLD.to_string(),
        );
        assert_eq!(
            s.calls.get(&tail),
            Some(&1),
            "a b.w out of the function is a call"
        );
        // The cbz to its own body is not a call.
        assert_eq!(s.calls.len(), 4);
    }

    #[test]
    fn an_unknown_root_is_not_an_empty_pass() {
        assert!(Program::parse(DIS).reachable("TIM7").is_none());
    }

    #[test]
    fn names_lose_their_hash_and_escapes() {
        assert_eq!(
            normalize(
                "_$LT$core..iter..adapters..enumerate..Enumerate$LT$I$GT$$u20$as$u20$core..iter..traits..iterator..Iterator$GT$::next::hbcec8021992e764c"
            ),
            "<core::iter::adapters::enumerate::Enumerate<I> as core::iter::traits::iterator::Iterator>::next"
        );
        assert_eq!(normalize("OUTLINED_FUNCTION_239"), "OUTLINED_FUNCTION_*");
        assert_eq!(
            normalize("a::hash_map::h12"),
            "a::hash_map::h12",
            "not a hash"
        );
    }

    #[test]
    fn baseline_round_trips() {
        let mut s = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let text = s.render("test");
        s.cold.clear();
        assert_eq!(Summary::parse(&text).unwrap(), s);
    }

    #[test]
    fn linker_padding_is_not_code() {
        let dis = DIS.replace(
            " 8000120: bd10         \tpop\t{r4, pc}\n",
            " 8000120: bd10         \tpop\t{r4, pc}\n 8000122: d4d4         \tbmi\t0x8000138 <unrelated+0x0>\n",
        );
        let s = Program::parse(&dis).reachable("TIM6_DAC").unwrap();
        assert!(!s.funcs.contains_key("unrelated"));
        assert_eq!(s.funcs["platform_embassy::dshot::frame"].insns, 5);
    }

    #[test]
    fn identical_code_passes() {
        let s = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let r = compare(&s, &s, Tolerance::default());
        assert!(r.failures.is_empty() && r.notes.is_empty());
    }

    #[test]
    fn a_new_out_of_line_callee_fails() {
        let base = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let dis = DIS.replace(
            " 8000108: 4788         \tblx\tr1\n",
            " 8000108: f000 f816    \tbl\t0x8000138 <unrelated>\n",
        );
        let cur = Program::parse(&dis).reachable("TIM6_DAC").unwrap();
        let r = compare(&base, &cur, Tolerance::default());
        assert!(
            r.failures
                .iter()
                .any(|l| l.starts_with("NEW FUNCTION  unrelated"))
        );
        assert!(
            r.failures
                .iter()
                .any(|l| l.contains("TIM6_DAC -> unrelated: 0 -> 1"))
        );
    }

    #[test]
    fn growth_within_tolerance_passes_beyond_it_fails() {
        let base = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let mut cur = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        cur.funcs.get_mut("TIM6_DAC").unwrap().insns += 8;
        let tol = Tolerance {
            total_pct: 100,
            ..Tolerance::default()
        };
        assert!(compare(&base, &cur, tol).failures.is_empty());
        cur.funcs.get_mut("TIM6_DAC").unwrap().insns += 1;
        let r = compare(&base, &cur, tol);
        assert!(r.failures[0].starts_with("GREW          TIM6_DAC: 6 -> 15 insns"));
    }

    #[test]
    fn shrinking_passes_with_a_note() {
        let base = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        let mut cur = Program::parse(DIS).reachable("TIM6_DAC").unwrap();
        cur.calls.clear();
        let r = compare(&base, &cur, Tolerance::default());
        assert!(r.failures.is_empty());
        assert_eq!(r.notes.len(), 4);
    }
}
