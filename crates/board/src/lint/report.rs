// SPDX-License-Identifier: BSD-3-Clause
//! The lint's findings: severity, level, the report.

use std::fmt;
use std::string::String;
use std::vec::Vec;

/// Severity of a finding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// The board is rejected.
    Error,
    /// The board passes, but a human should look.
    Warning,
}

/// ADR-0008 validation level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Level 1: schema.
    Schema,
    /// Level 2: resource conflict.
    Resource,
    /// Task placement on cores and executors (ADR-0031).
    Placement,
}

/// A single finding.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    /// Severity.
    pub severity: Severity,
    /// Level.
    pub level: Level,
    /// Readable description: place + problem + (if any) options.
    pub message: String,
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self.severity {
            Severity::Error => "error",
            Severity::Warning => "warning",
        };
        let l = match self.level {
            Level::Schema => "schema",
            Level::Resource => "resource",
            Level::Placement => "placement",
        };
        write!(f, "{s}[{l}]: {}", self.message)
    }
}

/// Lint result.
#[derive(Debug, Default)]
pub struct Report {
    /// Findings, in the order they were found.
    pub diagnostics: Vec<Diagnostic>,
    /// Successful resource assignment: `(request, chosen resource)`. Empty if there is an
    /// error.
    pub assignment: Vec<(String, String)>,
}

impl Report {
    /// Whether the board was rejected.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    pub(super) fn push(&mut self, severity: Severity, level: Level, message: String) {
        self.diagnostics.push(Diagnostic {
            severity,
            level,
            message,
        });
    }
    pub(crate) fn schema(&mut self, m: String) {
        self.push(Severity::Error, Level::Schema, m);
    }
    pub(super) fn resource(&mut self, m: String) {
        self.push(Severity::Error, Level::Resource, m);
    }
    pub(crate) fn placement(&mut self, m: String) {
        self.push(Severity::Error, Level::Placement, m);
    }
}
