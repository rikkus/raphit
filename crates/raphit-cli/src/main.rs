//! Command line front end for `raphit`.
//!
//! Examples:
//! ```text
//! raphit list
//! raphit run hierarchical graph.graphml -o out.json
//! raphit run hierarchical graph.graphml -o out.svg --format svg
//! raphit run label_placement graph.json --options opts.json -o out.json
//! raphit audit graph.graphml
//! raphit verify graph.graphml --layout hierarchical
//! ```

use raphit::graphml::parse_graphml_bytes;
use raphit::render::{render_svg, RenderOptions};
use raphit::validation::{audit, AuditReport};
use raphit::{apply_layout, catalog, LayoutKind, LayoutOptions, LayoutReport, Orientation};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const VERSION: &str = env!("CARGO_PKG_VERSION");

fn usage() -> String {
    format!(
        r#"raphit {VERSION} — graph layout algorithms, edge routing and label placement

USAGE:
  raphit list [--json]
  raphit info <layout-id>
  raphit run --layout <id> <input> [options]
  raphit audit <input> [--json]
  raphit verify <input> --layout <id> [options]
  raphit catalog-json

LAYOUT INPUT:
  <input> may be a .graphml/.graphmlz file or a JSON serialization of Graph
  (nodes, edges, tables).  LAYOUT may be any id from `raphit list`.

RUN OPTIONS:
  -o, --output <path>      Output file; stdout when omitted
  --format <json|svg>      Output format (default: infer from extension, else json)
  --options <file|json>    Partial LayoutOptions JSON merged over defaults
  --report <path|->        Write the LayoutReport JSON
  --seed <u64>             Override LayoutOptions::seed
  --orientation <id>       top_to_bottom | left_to_right | bottom_to_top | right_to_left
  --width <px>             SVG output width (default 1200)
  --title <text>           SVG title
  --show-ids               Render node ids in SVG
  --no-verify              Skip post-layout audit output
  --strict                 Exit non-zero if structural or route audit is not clean
  --quiet                  Suppress progress/audit messages on stderr

EXAMPLES:
  raphit run orthogonal_classic testdata/graphml/examples/layout/orthogonal1.graphml -o out.svg --format svg
  raphit run hierarchical graph.graphml --options '{{"orientation":"left_to_right","seed":7}}' -o out.json
  raphit verify graph.graphml --layout orthogonal_classic --strict
"#
    )
}

fn print_list(as_json: bool) {
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&catalog()).expect("catalog serialization")
        );
        return;
    }
    println!(
        "{:<3} {:<24} {:<20} {:<14} {}",
        "#", "ID", "NAME", "FAMILY", "SUMMARY"
    );
    for (i, info) in catalog().iter().enumerate() {
        println!(
            "{:<3} {:<24} {:<20} {:<14} {}",
            i + 1,
            info.id,
            info.name,
            info.family,
            info.summary
        );
    }
    println!("\n32 layouts in the raphit catalog.");
}

fn print_info(kind: LayoutKind) {
    let info = kind.info();
    println!("id:      {}", info.id);
    println!("name:    {}", info.name);
    println!("family:  {}", info.family);
    println!("summary: {}", info.summary);
}

fn next_value(args: &[String], i: &mut usize, flag: &str) -> Result<String, String> {
    if *i + 1 >= args.len() {
        return Err(format!("missing value for {flag}"));
    }
    *i += 1;
    Ok(args[*i].clone())
}

fn is_graphml_path(path: &Path) -> bool {
    matches!(
        path.extension()
            .and_then(|s| s.to_str())
            .map(|s| s.to_ascii_lowercase())
            .as_deref(),
        Some("graphml") | Some("graphmlz") | Some("xml")
    )
}

fn load_graph(path: &Path) -> Result<raphit::Graph, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    // Try JSON first by extension or content; fall back to GraphML.
    let is_json_ext = matches!(
        path.extension()
            .and_then(|s| s.to_str())
            .map(|s| s.to_ascii_lowercase())
            .as_deref(),
        Some("json")
    );
    let looks_json = bytes
        .iter()
        .find(|b| !b.is_ascii_whitespace())
        .is_some_and(|b| *b == b'{');
    if is_json_ext || looks_json {
        match serde_json::from_slice::<raphit::Graph>(&bytes) {
            Ok(g) => return Ok(g),
            Err(e) if is_json_ext => {
                return Err(format!("invalid Graph JSON {}: {e}", path.display()))
            }
            Err(_) => {}
        }
    }
    if is_graphml_path(path) || bytes.starts_with(&[0x1f, 0x8b]) || bytes.starts_with(b"<?xml") {
        return parse_graphml_bytes(&bytes).map_err(|e| format!("{}: {e}", path.display()));
    }
    // Last resort: try JSON again, then GraphML.
    serde_json::from_slice::<raphit::Graph>(&bytes).map_err(|e| {
        format!(
            "cannot parse {} as Graph JSON or GraphML: {e}",
            path.display()
        )
    })
}

fn load_options(spec: Option<&str>) -> Result<LayoutOptions, String> {
    let Some(spec) = spec else {
        return Ok(LayoutOptions::default());
    };
    let text = if let Ok(s) = std::fs::read_to_string(spec) {
        s
    } else {
        spec.to_string()
    };
    serde_json::from_str::<LayoutOptions>(&text).map_err(|e| format!("invalid options JSON: {e}"))
}

fn write_output(path: Option<&Path>, content: &str) -> Result<(), String> {
    if let Some(p) = path {
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() && !parent.exists() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
            }
        }
        std::fs::write(p, content).map_err(|e| format!("cannot write {}: {e}", p.display()))
    } else {
        print!("{content}");
        if !content.ends_with('\n') {
            println!();
        }
        Ok(())
    }
}

fn report_audit(a: &AuditReport, quiet: bool) -> (bool, bool) {
    let structural_ok = a.structural_issues.is_empty();
    let routes_ok = a.clean_routes();
    if !quiet {
        eprintln!(
            "[audit] nodes={} edges={} groups={} | structural={} | routes: non-orthogonal={} node-crossings={} endpoint-issues={} | bends={} crossings={} all-routed={}",
            a.node_count,
            a.edge_count,
            a.group_count,
            if structural_ok { "clean" } else { "ISSUES" },
            a.non_orthogonal_edges.len(),
            a.route_node_crossings.len(),
            a.route_endpoint_issues.len(),
            a.bends,
            a.crossings,
            a.all_routed,
        );
        for issue in a.structural_issues.iter().take(8) {
            eprintln!("  ! {issue}");
        }
        if a.structural_issues.len() > 8 {
            eprintln!("  ! ... and {} more", a.structural_issues.len() - 8);
        }
    }
    (structural_ok, routes_ok)
}

fn parse_orientation(s: &str) -> Result<Orientation, String> {
    Orientation::from_id(s).ok_or_else(|| {
        format!("unknown orientation '{s}' (expected top_to_bottom, left_to_right, bottom_to_top, right_to_left)")
    })
}

struct RunSettings {
    layout: Option<String>,
    input: Option<PathBuf>,
    output: Option<PathBuf>,
    format: Option<String>,
    options: Option<String>,
    report: Option<String>,
    seed: Option<u64>,
    orientation: Option<Orientation>,
    width: f64,
    height: f64,
    title: Option<String>,
    show_ids: bool,
    verify: bool,
    strict: bool,
    quiet: bool,
}

impl Default for RunSettings {
    fn default() -> Self {
        Self {
            layout: None,
            input: None,
            output: None,
            format: None,
            options: None,
            report: None,
            seed: None,
            orientation: None,
            width: 1200.0,
            height: 1400.0,
            title: None,
            show_ids: false,
            verify: true,
            strict: false,
            quiet: false,
        }
    }
}

fn parse_run_args(args: &[String]) -> Result<RunSettings, String> {
    let mut s = RunSettings::default();
    let mut positionals: Vec<String> = Vec::new();
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let (flag, inline) = if let Some((f, v)) = a.split_once('=') {
            (f, Some(v.to_string()))
        } else {
            (a, None)
        };
        let take = |flag: &str, i: &mut usize| -> Result<String, String> {
            if let Some(v) = &inline {
                Ok(v.clone())
            } else {
                next_value(args, i, flag)
            }
        };
        match flag {
            "-h" | "--help" => return Err("__HELP__".to_string()),
            "--layout" | "-l" => s.layout = Some(take(flag, &mut i)?),
            "--input" | "-i" => s.input = Some(PathBuf::from(take(flag, &mut i)?)),
            "--output" | "-o" => s.output = Some(PathBuf::from(take(flag, &mut i)?)),
            "--format" | "-f" => s.format = Some(take(flag, &mut i)?),
            "--options" => s.options = Some(take(flag, &mut i)?),
            "--report" => s.report = Some(take(flag, &mut i)?),
            "--seed" => {
                let v = take(flag, &mut i)?;
                s.seed = Some(
                    v.parse::<u64>()
                        .map_err(|_| format!("invalid --seed '{v}'"))?,
                );
            }
            "--orientation" | "--orient" => {
                s.orientation = Some(parse_orientation(&take(flag, &mut i)?)?)
            }
            "--width" => {
                let v = take(flag, &mut i)?;
                s.width = v
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --width '{v}'"))?;
            }
            "--height" | "--max-height" => {
                let v = take(flag, &mut i)?;
                s.height = v
                    .parse::<f64>()
                    .map_err(|_| format!("invalid --height '{v}'"))?;
            }
            "--title" => s.title = Some(take(flag, &mut i)?),
            "--show-ids" => s.show_ids = true,
            "--no-verify" => s.verify = false,
            "--strict" => s.strict = true,
            "--quiet" | "-q" => s.quiet = true,
            "--" => {
                i += 1;
                while i < args.len() {
                    positionals.push(args[i].clone());
                    i += 1;
                }
            }
            other if other.starts_with('-') => {
                return Err(format!("unknown option '{other}' (try --help)"));
            }
            _ => positionals.push(a.to_string()),
        }
        i += 1;
    }
    // Positional forms: `run <layout> <input>` and `run <input> --layout <id>`.
    if s.layout.is_none() && !positionals.is_empty() {
        s.layout = Some(positionals.remove(0));
    }
    if s.input.is_none() && !positionals.is_empty() {
        s.input = Some(PathBuf::from(positionals.remove(0)));
    }
    if !positionals.is_empty() {
        return Err(format!(
            "unexpected positional argument '{}'",
            positionals[0]
        ));
    }
    Ok(s)
}

fn cmd_run(args: &[String]) -> Result<(bool, bool), String> {
    let s = parse_run_args(args)?;
    let kind_id = s
        .layout
        .as_deref()
        .ok_or_else(|| "run requires --layout <id>".to_string())?;
    let kind = LayoutKind::from_id(kind_id).ok_or_else(|| {
        format!("unknown layout '{kind_id}'; run `raphit list` to see all 32 ids")
    })?;
    let input = s
        .input
        .as_deref()
        .ok_or_else(|| "run requires an input graph path".to_string())?;
    let mut graph = load_graph(input)?;
    let mut options = load_options(s.options.as_deref())?;
    if let Some(seed) = s.seed {
        options.seed = seed;
    }
    if let Some(o) = s.orientation {
        options.orientation = o;
    }
    // Selecting `tree_balloon` uses the balloon options; normalise a
    // conflicting style override on the shared tree option block.
    if kind == LayoutKind::TreeDirected && options.tree.style == raphit::TreeLayoutStyle::Balloon {
        options.tree.style = raphit::TreeLayoutStyle::Directed;
    }
    let before = graph.clone();
    let report: LayoutReport =
        apply_layout(&mut graph, kind, &options).map_err(|e| format!("layout failed: {e}"))?;

    let audit_report = audit(&graph);
    let (structural_ok, routes_ok) = if s.verify {
        report_audit(&audit_report, s.quiet)
    } else {
        (true, true)
    };
    if !s.quiet {
        eprintln!(
            "[layout] requested={} effective={} seed={} orientation={} warnings={}",
            report.requested,
            report.effective,
            options.seed,
            options.orientation.id(),
            report.warnings.len()
        );
        for w in &report.warnings {
            eprintln!("  warning: {w}");
        }
        let moved_nodes = before
            .nodes
            .iter()
            .zip(graph.nodes.iter())
            .filter(|(a, b)| {
                !a.center.is_approx(b.center, 1e-9)
                    || (a.width - b.width).abs() > 1e-9
                    || (a.height - b.height).abs() > 1e-9
            })
            .count();
        let changed_edges = before
            .edges
            .iter()
            .zip(graph.edges.iter())
            .filter(|(a, b)| a.route != b.route)
            .count();
        eprintln!("[layout] moved_nodes={moved_nodes} rewritten_edges={changed_edges}");
    }

    let format = s.format.clone().unwrap_or_else(|| {
        if let Some(out) = &s.output {
            if out
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("svg"))
            {
                "svg".to_string()
            } else {
                "json".to_string()
            }
        } else {
            "json".to_string()
        }
    });
    let content = match format.to_ascii_lowercase().as_str() {
        "json" => serde_json::to_string_pretty(&graph).map_err(|e| e.to_string())?,
        "svg" => {
            let ro = RenderOptions {
                width: s.width,
                max_height: s.height,
                title: s
                    .title
                    .clone()
                    .or_else(|| Some(format!("{} — {}", kind.display_name(), kind.id()))),
                show_node_ids: s.show_ids,
                ..RenderOptions::default()
            };
            render_svg(&graph, &ro)
        }
        other => {
            return Err(format!(
                "unsupported output format '{other}' (use json or svg)"
            ))
        }
    };
    write_output(s.output.as_deref(), &content)?;
    if let Some(rp) = &s.report {
        let mut obj = serde_json::to_value(&report).map_err(|e| e.to_string())?;
        if let Some(m) = obj.as_object_mut() {
            m.insert(
                "audit".to_string(),
                serde_json::to_value(&audit_report).map_err(|e| e.to_string())?,
            );
            m.insert("seed".to_string(), serde_json::json!(options.seed));
            m.insert(
                "orientation".to_string(),
                serde_json::json!(options.orientation.id()),
            );
        }
        let txt = serde_json::to_string_pretty(&obj).map_err(|e| e.to_string())?;
        if rp == "-" {
            println!("{txt}");
        } else {
            write_output(Some(Path::new(rp)), &txt)?;
        }
    }
    Ok((structural_ok, routes_ok))
}

fn cmd_audit(args: &[String]) -> Result<(), String> {
    let mut input = None;
    let mut as_json = false;
    let mut strict = false;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--json" => as_json = true,
            "--strict" => strict = true,
            a if a.starts_with('-') => return Err(format!("unknown option '{a}'")),
            a => {
                if input.is_none() {
                    input = Some(PathBuf::from(a));
                } else {
                    return Err(format!("unexpected argument '{a}'"));
                }
            }
        }
        i += 1;
    }
    let input = input.ok_or_else(|| "audit requires an input graph".to_string())?;
    let graph = load_graph(&input)?;
    let a = audit(&graph);
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&a).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Graph: {} nodes, {} edges, {} groups",
            a.node_count, a.edge_count, a.group_count
        );
        if a.structural_issues.is_empty() {
            println!("Structural: clean");
        } else {
            println!("Structural: {} issue(s)", a.structural_issues.len());
            for issue in &a.structural_issues {
                println!("  - {issue}");
            }
        }
        println!("Node overlaps: {}", a.node_overlaps.len());
        println!(
            "Group containment violations: {}",
            a.group_containment_violations.len()
        );
        println!("Non-orthogonal edges: {}", a.non_orthogonal_edges.len());
        println!("Route-node crossings: {}", a.route_node_crossings.len());
        println!("Route endpoint issues: {}", a.route_endpoint_issues.len());
        println!("Bends: {} | Edge crossings: {}", a.bends, a.crossings);
        println!("All edges routed: {}", a.all_routed);
    }
    if strict && !a.structural_issues.is_empty() {
        return Err("audit failed: structural issues present".to_string());
    }
    Ok(())
}

fn cmd_verify(args: &[String]) -> Result<(bool, bool), String> {
    // `verify` is `run --no-verify` with strict defaults, but supports the
    // same flags so contracts can be checked in CI (`--strict` implied).
    let mut args2 = args.to_vec();
    args2.push("--strict".to_string());
    cmd_run(&args2)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "-h" || a == "--help") {
        println!("{}", usage());
        return ExitCode::SUCCESS;
    }
    if args[0] == "--version" || args[0] == "-V" {
        println!("raphit {VERSION}");
        return ExitCode::SUCCESS;
    }
    let cmd = args[0].as_str();
    let rest = &args[1..];
    let result: Result<(bool, bool), String> = match cmd {
        "list" | "layouts" => {
            print_list(rest.iter().any(|a| a == "--json"));
            Ok((true, true))
        }
        "catalog-json" => {
            print_list(true);
            Ok((true, true))
        }
        "info" | "describe" => {
            if rest.is_empty() {
                Err("info requires a layout id".to_string())
            } else {
                match LayoutKind::from_id(&rest[0]) {
                    Some(k) => {
                        print_info(k);
                        Ok((true, true))
                    }
                    None => Err(format!("unknown layout '{}'", rest[0])),
                }
            }
        }
        "audit" => cmd_audit(rest).map(|_| (true, true)),
        "run" => cmd_run(rest),
        "verify" => cmd_verify(rest),
        other => Err(format!("unknown command '{other}'; try --help")),
    };
    match result {
        Ok((structural_ok, routes_ok)) => {
            if cmd == "run" || cmd == "verify" {
                let strict = rest.iter().any(|a| a == "--strict" || a == "--strict=true");
                if strict && (!structural_ok || !routes_ok) {
                    eprintln!(
                        "[verify] failed: structural_ok={structural_ok} routes_ok={routes_ok}"
                    );
                    return ExitCode::from(1);
                }
                if !structural_ok {
                    eprintln!(
                        "[verify] WARNING: structural issues detected (use --strict to fail)"
                    );
                }
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            if e == "__HELP__" {
                println!("{}", usage());
                ExitCode::SUCCESS
            } else {
                eprintln!("error: {e}");
                ExitCode::from(2)
            }
        }
    }
}
