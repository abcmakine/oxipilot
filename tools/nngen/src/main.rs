// SPDX-License-Identifier: BSD-3-Clause
//! Generates the core's neural network models (ADR-0054, stage NN1).
//!
//! Every folder `models/<name>/` holds a `model.json` (the trained
//! network in the format of [`read`]) and a `golden.json` (inputs and
//! the trainer's outputs for them); with a `model.onnx` beside them, the
//! layers come from the ONNX file ([`onnx`], stage NNd) and the rest
//! from `model.json`. For each, `nngen`:
//!
//! 1. reads and checks the model: shapes chain, values finite, origin
//!    and licence given;
//! 2. runs the golden inputs through `core-nn`'s own forward pass, the
//!    one the board runs, and refuses the model if an output differs from
//!    the trainer's by more than the golden tolerance;
//! 3. writes `crates/core-nn/src/models/<module>.rs` (`<module>` is
//!    `<name>` with `-` as `_`), and the two lists every model has a line
//!    in: `crates/core-nn/src/models/mod.rs` and
//!    `crates/core-nn/tests/models.rs` (`model_tests!`).
//!
//! ```text
//! nngen                 # every model under models/, and the two lists
//! nngen models/<name>   # that model, and the two lists
//! nngen --check         # every generated file current? (a gate can run it)
//! ```

mod check;
mod emit;
mod onnx;
mod read;

use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// The repository root (this tool lives in `tools/nngen`).
fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A generated file and the text it should hold.
struct Out {
    path: PathBuf,
    text: String,
}

/// Every model folder under `models/`, sorted by name.
fn model_dirs(root: &Path) -> Result<Vec<PathBuf>, String> {
    let dir = root.join("models");
    let rd = std::fs::read_dir(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let mut v: Vec<PathBuf> = rd
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.join("model.json").is_file())
        .collect();
    v.sort();
    Ok(v)
}

/// The files of one model folder.
fn generate(dir: &Path, root: &Path) -> Result<(String, Out), String> {
    let onnx = dir.join("model.onnx");
    let onnx = onnx.is_file().then_some(onnx.as_path());
    let model = read::model(&dir.join("model.json"), onnx)?;
    let name = dir
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| format!("{}: not a folder name", dir.display()))?;
    if model.name != name {
        return Err(format!(
            "{}: \"name\" is {:?}, the folder is {name:?}",
            dir.display(),
            model.name
        ));
    }
    let golden = read::golden(&dir.join("golden.json"), &model)?;
    let worst = check::golden(&model, &golden)?;
    let module = emit::module_name(name)?;
    let text = emit::model(&model, &golden);
    println!(
        "nngen: {name}: {} -> {} ({} layers), {} MACs, {} parameters, {} B of weights, golden {} vectors, worst error {worst:e}",
        model.inputs.len(),
        model.outputs.len(),
        model.layers.len(),
        model.macs(),
        model.parameters(),
        model.parameters() * 4,
        golden.inputs.len(),
    );
    let path = root
        .join("crates/core-nn/src/models")
        .join(format!("{module}.rs"));
    Ok((module, Out { path, text }))
}

fn run(check_only: bool, only: &[String]) -> Result<bool, String> {
    let root = root();
    let all = model_dirs(&root)?;
    let mut modules = Vec::new();
    let mut outs = Vec::new();
    for dir in &all {
        let name = dir.file_name().and_then(|n| n.to_str()).unwrap_or("");
        let wanted = only.is_empty()
            || only
                .iter()
                .any(|o| Path::new(o).file_name().and_then(|n| n.to_str()) == Some(name));
        if wanted {
            let (module, out) = generate(dir, &root)?;
            modules.push(module);
            outs.push(out);
        } else {
            modules.push(emit::module_name(name)?);
        }
    }
    for o in only {
        let name = Path::new(o)
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("");
        if !all
            .iter()
            .any(|d| d.file_name().and_then(|n| n.to_str()) == Some(name))
        {
            return Err(format!("{o}: no models/{name}/model.json"));
        }
    }
    outs.push(Out {
        path: root.join("crates/core-nn/src/models/mod.rs"),
        text: emit::mod_list(&modules),
    });
    outs.push(Out {
        path: root.join("crates/core-nn/tests/models.rs"),
        text: emit::test_list(&modules),
    });

    let mut current = true;
    for o in &outs {
        let shown = o
            .path
            .strip_prefix(&root)
            .unwrap_or(&o.path)
            .display()
            .to_string()
            .replace('\\', "/");
        let old = std::fs::read_to_string(&o.path).unwrap_or_default();
        if old.replace("\r\n", "\n") == o.text {
            continue;
        }
        if check_only {
            eprintln!("nngen: {shown} is stale; run: cargo run -p nngen");
            current = false;
        } else {
            std::fs::write(&o.path, &o.text).map_err(|e| format!("{shown}: {e}"))?;
            println!("nngen: wrote {shown}");
        }
    }
    Ok(current)
}

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let check_only = args.first().is_some_and(|a| a == "--check");
    if check_only {
        args.remove(0);
    }
    if args.iter().any(|a| a.starts_with('-')) {
        eprintln!("usage: nngen [--check] [models/<name> ...]");
        return ExitCode::from(2);
    }
    match run(check_only, &args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("nngen: {e}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The `test` gate catches a model folder changed without
    /// regenerating, until `nngen --check` has a gate of its own.
    #[test]
    fn the_generated_models_are_current() {
        assert_eq!(run(true, &[]), Ok(true));
    }
}
