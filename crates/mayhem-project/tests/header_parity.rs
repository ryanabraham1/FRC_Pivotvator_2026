//! The generated Rust data equals src/main/include/commands/MayhemProject.h, the header Mayhem's
//! own exporter writes from the same robot.mayhem.json: every number (bit for bit), string,
//! enum, flag and manifest part, and every guard (evaluated against the header's guard
//! expressions over many signal assignments). Parses the header with a small brace-init parser.

use mayhem::*;
use mayhem_project as gen;
use std::collections::HashMap;

const HEADER: &str = include_str!("../../../src/main/include/commands/MayhemProject.h");

// ---------------------------------------------------------------------------------------------
// A parser for the header's brace initializers and guard expressions
// ---------------------------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum V {
    Str(String),
    Num(f64),
    Id(String),
    Call(String, Vec<V>),
    Brace(Option<String>, Vec<V>),
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

impl<'a> Parser<'a> {
    fn new(text: &'a str) -> Self {
        Parser {
            s: text.as_bytes(),
            i: 0,
        }
    }
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn peek(&mut self) -> u8 {
        self.ws();
        *self.s.get(self.i).unwrap_or(&0)
    }
    fn eat(&mut self, c: u8) -> bool {
        if self.peek() == c {
            self.i += 1;
            true
        } else {
            false
        }
    }
    fn rest(&self) -> &'a str {
        std::str::from_utf8(&self.s[self.i..]).unwrap()
    }
    fn value(&mut self) -> V {
        match self.peek() {
            b'"' => V::Str(self.string()),
            b'{' => {
                self.i += 1;
                V::Brace(None, self.list(b'}'))
            }
            c if c.is_ascii_digit() || c == b'-' => {
                let start = self.i;
                while self.i < self.s.len()
                    && (self.s[self.i].is_ascii_digit() || b".-+eE".contains(&self.s[self.i]))
                {
                    self.i += 1;
                }
                let text = std::str::from_utf8(&self.s[start..self.i]).unwrap();
                V::Num(text.parse().unwrap_or_else(|_| panic!("bad number {text}")))
            }
            _ => {
                let start = self.i;
                while self.i < self.s.len()
                    && (self.s[self.i].is_ascii_alphanumeric()
                        || b"_:.<>".contains(&self.s[self.i]))
                {
                    self.i += 1;
                }
                assert!(
                    self.i > start,
                    "unexpected input at: {}",
                    &self.rest()[..40.min(self.rest().len())]
                );
                let id = std::str::from_utf8(&self.s[start..self.i])
                    .unwrap()
                    .to_string();
                if self.eat(b'(') {
                    V::Call(id, self.list(b')'))
                } else if self.eat(b'{') {
                    V::Brace(Some(id), self.list(b'}'))
                } else {
                    V::Id(id)
                }
            }
        }
    }
    fn list(&mut self, close: u8) -> Vec<V> {
        let mut items = Vec::new();
        loop {
            if self.eat(close) {
                return items;
            }
            items.push(self.value());
            if !self.eat(b',') {
                assert!(
                    self.eat(close),
                    "expected '{}' at: {}",
                    close as char,
                    &self.rest()[..40.min(self.rest().len())]
                );
                return items;
            }
        }
    }
    /// A C++ string literal as the exporter writes it: \" \\ and 3-digit octal UTF-8 bytes.
    fn string(&mut self) -> String {
        assert!(self.eat(b'"'));
        let mut bytes = Vec::new();
        loop {
            let c = self.s[self.i];
            self.i += 1;
            match c {
                b'"' => break,
                b'\\' => {
                    let e = self.s[self.i];
                    if e.is_ascii_digit() {
                        let mut v = 0u32;
                        let mut n = 0;
                        while n < 3 && self.s[self.i].is_ascii_digit() {
                            v = v * 8 + (self.s[self.i] - b'0') as u32;
                            self.i += 1;
                            n += 1;
                        }
                        bytes.push(v as u8);
                    } else {
                        self.i += 1;
                        bytes.push(match e {
                            b'n' => b'\n',
                            b't' => b'\t',
                            b'r' => b'\r',
                            other => other,
                        });
                    }
                }
                other => bytes.push(other),
            }
        }
        String::from_utf8(bytes).expect("header strings are UTF-8")
    }
}

fn parse(text: &str) -> V {
    let mut p = Parser::new(text);
    let v = p.value();
    assert!(p.rest().trim().is_empty(), "trailing input: {}", p.rest());
    v
}

fn items(v: &V) -> &[V] {
    match v {
        V::Brace(_, items) => items,
        other => panic!("expected a brace list, got {other:?}"),
    }
}
fn num(v: &V) -> f64 {
    match v {
        V::Num(n) => *n,
        other => panic!("expected a number, got {other:?}"),
    }
}
fn text(v: &V) -> &str {
    match v {
        V::Str(s) => s,
        V::Brace(Some(t), inner) if t == "std::string_view" => text(&inner[0]),
        other => panic!("expected a string, got {other:?}"),
    }
}
fn flag(v: &V) -> bool {
    match v {
        V::Id(id) if id == "true" => true,
        V::Id(id) if id == "false" => false,
        other => panic!("expected a bool, got {other:?}"),
    }
}
fn id(v: &V) -> &str {
    match v {
        V::Id(id) => id,
        V::Call(id, _) => id,
        other => panic!("expected an identifier, got {other:?}"),
    }
}
/// The enumerator of `mayhem::NodeKind::Pose` ("Pose"), to compare with a Rust Debug name.
fn enumerator(v: &V) -> &str {
    id(v).rsplit("::").next().unwrap()
}
fn same(a: f64, b: f64, what: &str) {
    assert_eq!(a.to_bits(), b.to_bits(), "{what}: Rust {a} vs C++ {b}");
}
fn same_pose(rust: Pose, cpp: &V, what: &str) {
    let p = items(cpp);
    same(rust.x, num(&p[0]), &format!("{what}.x"));
    same(rust.y, num(&p[1]), &format!("{what}.y"));
    same(rust.heading, num(&p[2]), &format!("{what}.heading"));
}
/// `mayhem::SignalValue{...}` contents (or a bare literal) as a SignalValue.
fn signal_value(v: &V) -> SignalValue<'_> {
    match v {
        V::Brace(Some(t), inner) if t == "mayhem::SignalValue" => signal_value(&inner[0]),
        V::Brace(Some(t), inner) if t == "double" => SignalValue::Number(num(&inner[0])),
        V::Brace(Some(t), inner) if t == "std::string_view" => SignalValue::Str(text(&inner[0])),
        V::Id(_) => SignalValue::Bool(flag(v)),
        other => panic!("expected a signal value, got {other:?}"),
    }
}
fn same_signal(rust: SignalValue, cpp: SignalValue, what: &str) {
    match (rust, cpp) {
        (SignalValue::Number(a), SignalValue::Number(b)) => same(a, b, what),
        (a, b) => assert_eq!(a, b, "{what}"),
    }
}

// ---------------------------------------------------------------------------------------------
// The header's declarations, by namespace
// ---------------------------------------------------------------------------------------------

#[derive(Default)]
struct Namespace {
    decls: HashMap<String, V>,
    guards: Vec<V>,
    cases: Vec<V>,
    states: Vec<String>,
    /// (C++ type, field, initial) of the typed Inputs struct.
    fields: Vec<(String, String, V)>,
    /// key -> field, from Def::Signal.
    keys: Vec<(String, String)>,
    /// Fields ClearEvents resets.
    cleared: Vec<String>,
}

impl Namespace {
    fn decl(&self, name: &str) -> &V {
        self.decls
            .get(name)
            .unwrap_or_else(|| panic!("no declaration {name}"))
    }
    /// A std::array declaration's elements.
    fn array(&self, name: &str) -> &[V] {
        array_items(self.decl(name))
    }
}

fn array_items(v: &V) -> &[V] {
    let outer = items(v);
    match outer {
        [V::Brace(None, inner)] => inner,
        _ => outer,
    }
}

#[derive(Default)]
struct Header {
    root: Namespace,
    spaces: HashMap<String, Namespace>,
    aliases: Vec<(String, String)>,
}

fn brace_depth(line: &str) -> i32 {
    let mut depth = 0;
    let mut in_string = false;
    let mut escape = false;
    for c in line.chars() {
        if in_string {
            if escape {
                escape = false;
            } else if c == '\\' {
                escape = true;
            } else if c == '"' {
                in_string = false;
            }
        } else if c == '"' {
            in_string = true;
        } else if c == '{' {
            depth += 1;
        } else if c == '}' {
            depth -= 1;
        }
    }
    depth
}

/// `(EXPR).value_or(false);` -> EXPR.
fn guard_expression(code: &str) -> V {
    let start = code.find("return (").unwrap() + "return (".len();
    let end = code.rfind(").value_or(false);").unwrap();
    parse(&code[start..end])
}

fn read_header() -> Header {
    let mut header = Header::default();
    let mut current: Option<String> = None;
    let mut lines = HEADER.lines();
    let mut in_inputs = false;
    let mut in_def = false;
    while let Some(line) = lines.next() {
        let ns = match &current {
            Some(name) => header.spaces.entry(name.clone()).or_default(),
            None => &mut header.root,
        };
        if in_inputs {
            if line == "};" {
                in_inputs = false;
                continue;
            }
            let line = line.trim();
            let (ty, rest) = line.split_once(' ').unwrap();
            let (field, init) = rest.split_once(" = ").unwrap();
            let mut p = Parser::new(init);
            let value = p.value();
            assert!(p.eat(b';'), "field {field}");
            ns.fields.push((ty.to_string(), field.to_string(), value));
            continue;
        }
        if in_def {
            if line == "};" {
                in_def = false;
                continue;
            }
            let t = line.trim();
            if t.starts_with("case ") {
                ns.cases.push(guard_expression(t));
            } else if let Some(rest) = t.strip_prefix("if (key == ") {
                let (key, value) = rest.split_once(") return mayhem::SignalValue{").unwrap();
                let field = value
                    .trim_end_matches("};")
                    .trim_start_matches("std::string_view{")
                    .trim_end_matches('}');
                ns.keys.push((
                    text(&parse(key)).to_string(),
                    field.trim_start_matches("in.").to_string(),
                ));
            } else if let Some(rest) = t.strip_prefix("in.") {
                ns.cleared
                    .push(rest.split_once(" = ").unwrap().0.to_string());
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("namespace ") {
            if let Some((alias, target)) = rest.split_once(" = ") {
                header
                    .aliases
                    .push((alias.to_string(), target.trim_end_matches(';').to_string()));
            } else if let Some(name) = rest.strip_suffix(" {") {
                if name != "mayhem_generated" {
                    current = Some(name.to_string());
                }
            }
            continue;
        }
        if line == "}" {
            current = None;
            continue;
        }
        if line == "struct Inputs {" {
            in_inputs = true;
            continue;
        }
        if line == "struct Def {" {
            in_def = true;
            continue;
        }
        if let Some(rest) = line.strip_prefix("enum class State : int { ") {
            ns.states = rest
                .trim_end_matches(" };")
                .split(", ")
                .map(str::to_string)
                .collect();
            continue;
        }
        if line.starts_with("inline bool guard_") {
            ns.guards.push(guard_expression(line));
            continue;
        }
        if let Some(rest) = line.strip_prefix("inline constexpr ") {
            let mut code = rest.to_string();
            let mut depth = brace_depth(rest);
            while depth > 0 || !code.trim_end().ends_with(';') {
                let next = lines.next().expect("unterminated declaration");
                depth += brace_depth(next);
                code.push('\n');
                code.push_str(next);
            }
            let code = code.trim_end().trim_end_matches(';');
            let (_ty, rest) = code.split_once(' ').unwrap();
            let (name, value) = match rest.split_once(" = ") {
                Some((name, value)) if !name.contains('{') => (name.to_string(), parse(value)),
                _ => {
                    let brace = rest.find('{').unwrap();
                    (rest[..brace].to_string(), parse(&rest[brace..]))
                }
            };
            ns.decls.insert(name, value);
        }
    }
    header
}

// ---------------------------------------------------------------------------------------------
// Guards
// ---------------------------------------------------------------------------------------------

#[derive(Default)]
struct Signals(HashMap<String, SignalValue<'static>>);
impl SignalSource for Signals {
    fn signal(&self, key: &str) -> SignalValue<'_> {
        self.0.get(key).copied().unwrap_or_default()
    }
}
impl RobotHooks for Signals {}

fn op(v: &V) -> CompareOp {
    match enumerator(v) {
        "Eq" => CompareOp::Eq,
        "Gt" => CompareOp::Gt,
        "Lt" => CompareOp::Lt,
        other => panic!("op {other}"),
    }
}

fn eval(e: &V, signals: &dyn SignalSource) -> Option<bool> {
    match e {
        V::Brace(Some(t), inner) if t == "std::optional<bool>" => Some(flag(&inner[0])),
        V::Call(f, args) if f == "mayhem::Compare" => {
            let V::Call(signal, key) = &args[0] else {
                panic!("{args:?}")
            };
            assert_eq!(signal, "h.Signal");
            compare(
                signals.signal(text(&key[0])),
                op(&args[1]),
                signal_value(&args[2]),
            )
        }
        V::Call(f, args) if f == "mayhem::Not" => not(eval(&args[0], signals)),
        V::Call(f, args) if f == "mayhem::All" || f == "mayhem::Any" => {
            let values: Vec<Option<bool>> =
                items(&args[0]).iter().map(|x| eval(x, signals)).collect();
            if f == "mayhem::All" {
                all(&values)
            } else {
                any(&values)
            }
        }
        other => panic!("unknown guard expression {other:?}"),
    }
}

/// Every (key, literal) a guard compares; `actual` names the left side as written.
fn literals<'v>(e: &'v V, out: &mut Vec<(String, SignalValue<'v>)>) {
    match e {
        V::Call(f, args) if f == "mayhem::Compare" || f == "mayhem::CompareTyped" => {
            let key = match &args[0] {
                V::Call(_, key) => text(&key[0]).to_string(),
                V::Id(name) => name.clone(),
                V::Brace(_, inner) => id(&inner[0]).to_string(),
                other => panic!("{other:?}"),
            };
            out.push((key, signal_value(&args[2])));
        }
        V::Call(_, args) => args.iter().for_each(|a| literals(a, out)),
        V::Brace(_, inner) => inner.iter().for_each(|a| literals(a, out)),
        _ => {}
    }
}

/// The values a guard compares one signal with, and every candidate for it.
type Choice = (Vec<SignalValue<'static>>, Vec<SignalValue<'static>>);

/// A deterministic pseudo-random generator (no external crates).
struct Lcg(u64);
impl Lcg {
    /// Half the time one of the values the guard compares with (so conjunctions open), otherwise
    /// any candidate (missing, other types, near misses).
    fn pick(&mut self, (wanted, all): &Choice) -> SignalValue<'static> {
        if !wanted.is_empty() && self.next(2) == 0 {
            wanted[self.next(wanted.len())]
        } else {
            all[self.next(all.len())]
        }
    }
    fn next(&mut self, n: usize) -> usize {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 33) as usize) % n
    }
}

/// Candidate values for a signal compared with `wanted` (missing, wrong types, near misses).
fn candidates(
    wanted: &[SignalValue<'static>],
    typed: Option<InputType>,
) -> Vec<SignalValue<'static>> {
    let mut out = Vec::new();
    if typed.is_none() {
        out.push(SignalValue::None);
    }
    if typed.is_none() || typed == Some(InputType::Boolean) {
        out.push(SignalValue::Bool(true));
        out.push(SignalValue::Bool(false));
    }
    if typed.is_none() || typed == Some(InputType::Number) {
        out.push(SignalValue::Number(0.0));
        out.push(SignalValue::Number(f64::NAN));
        for w in wanted {
            if let SignalValue::Number(n) = w {
                out.extend([
                    SignalValue::Number(*n),
                    SignalValue::Number(n + 0.5),
                    SignalValue::Number(n - 0.5),
                ]);
            }
        }
    }
    if typed.is_none() || typed == Some(InputType::String) {
        out.push(SignalValue::Str(""));
        out.push(SignalValue::Str("other"));
        for w in wanted {
            if let SignalValue::Str(s) = w {
                out.push(SignalValue::Str(s));
            }
        }
    }
    out
}

fn leak(v: SignalValue<'_>) -> SignalValue<'static> {
    match v {
        SignalValue::Str(s) => SignalValue::Str(Box::leak(s.to_string().into_boxed_str())),
        SignalValue::None => SignalValue::None,
        SignalValue::Bool(b) => SignalValue::Bool(b),
        SignalValue::Number(n) => SignalValue::Number(n),
    }
}

/// A guard over `&dyn RobotHooks` (routines) or `&dyn SignalSource` (machines).
enum Guard {
    Routine(AutoGuard),
    Machine(MachineGuard),
}

fn check_guard(rust: Guard, cpp: &V, what: &str) {
    let mut found = Vec::new();
    literals(cpp, &mut found);
    let mut keys: Vec<String> = found.iter().map(|(k, _)| k.clone()).collect();
    keys.sort();
    keys.dedup();
    let choices: Vec<Choice> = keys
        .iter()
        .map(|k| {
            let wanted: Vec<_> = found
                .iter()
                .filter(|(key, _)| key == k)
                .map(|(_, v)| leak(*v))
                .collect();
            let all = candidates(&wanted, None);
            (wanted, all)
        })
        .collect();
    let mut rng = Lcg(0x5eed);
    let samples = if keys.is_empty() { 1 } else { 3000 };
    let mut seen = [false, false];
    for _ in 0..samples {
        let mut signals = Signals::default();
        for (k, c) in keys.iter().zip(&choices) {
            signals.0.insert(k.clone(), rng.pick(c));
        }
        let want = eval(cpp, &signals).unwrap_or(false);
        let got = match rust {
            Guard::Routine(g) => g(&signals),
            Guard::Machine(g) => g(&signals),
        };
        assert_eq!(got, want, "{what} with {:?}", signals.0);
        seen[want as usize] = true;
    }
    // Every guard here can be both open and closed, except "always".
    assert!(seen[1], "{what}: never true");
    assert!(seen[0] || keys.is_empty(), "{what}: never false");
}

// ---------------------------------------------------------------------------------------------
// Routines
// ---------------------------------------------------------------------------------------------

fn check_markers(rust: &[PathMarker], ns: &Namespace, data: &V, count: &V, what: &str) {
    if id(data) == "nullptr" {
        assert!(rust.is_empty() && num(count) == 0.0, "{what}: markers");
        return;
    }
    let name = id(data).trim_end_matches(".data");
    let cpp = ns.array(name);
    assert_eq!(rust.len(), cpp.len(), "{what}: marker count");
    for (k, (m, c)) in rust.iter().zip(cpp).enumerate() {
        let c = items(c);
        let what = format!("{what} marker {k}");
        let d = PathMarker::DEFAULT;
        assert_eq!(format!("{:?}", m.kind), enumerator(&c[0]), "{what} kind");
        same(m.t, num(&c[1]), &format!("{what} t"));
        same(m.heading, num(&c[2]), &format!("{what} heading"));
        let key = match &c[3] {
            V::Brace(None, inner) if inner.is_empty() => "",
            other => text(other),
        };
        assert_eq!(m.key, key, "{what} key");
        assert_eq!(
            m.profiled,
            c.get(4).map(flag).unwrap_or(d.profiled),
            "{what} profiled"
        );
        assert_eq!(
            format!("{:?}", m.trigger),
            c.get(5).map(enumerator).unwrap_or("Progress"),
            "{what} trigger"
        );
        same(
            m.distance,
            c.get(6).map(num).unwrap_or(d.distance),
            &format!("{what} distance"),
        );
        same(m.x, c.get(7).map(num).unwrap_or(d.x), &format!("{what} x"));
        same(m.y, c.get(8).map(num).unwrap_or(d.y), &format!("{what} y"));
        assert_eq!(m.hold, c.get(9).map(flag).unwrap_or(d.hold), "{what} hold");
    }
}

fn check_goal(g: &Goal, cpp: &V, ns: &Namespace, what: &str) {
    let c = items(cpp);
    if c.is_empty() {
        assert_eq!(*g, Goal::DEFAULT, "{what}: default goal");
        return;
    }
    let d = Goal::DEFAULT;
    let n = |i: usize, default: f64| c.get(i).map(num).unwrap_or(default);
    let b = |i: usize, default: bool| c.get(i).map(flag).unwrap_or(default);
    same_pose(g.pose, &c[0], &format!("{what} pose"));
    same(
        g.translation_tolerance,
        n(1, d.translation_tolerance),
        &format!("{what} translation_tolerance"),
    );
    same(
        g.rotation_tolerance,
        n(2, d.rotation_tolerance),
        &format!("{what} rotation_tolerance"),
    );
    same(
        g.velocity_tolerance,
        n(3, d.velocity_tolerance),
        &format!("{what} velocity_tolerance"),
    );
    same(
        g.settle_time,
        n(4, d.settle_time),
        &format!("{what} settle_time"),
    );
    same(
        g.handoff_radius,
        n(5, d.handoff_radius),
        &format!("{what} handoff_radius"),
    );
    assert_eq!(
        format!("{:?}", g.heading_mode),
        c.get(6).map(enumerator).unwrap_or("Fixed"),
        "{what} heading_mode"
    );
    same(g.aim_x, n(7, d.aim_x), &format!("{what} aim_x"));
    same(g.aim_y, n(8, d.aim_y), &format!("{what} aim_y"));
    assert_eq!(g.stop, b(9, d.stop), "{what} stop");
    assert_eq!(
        g.projected_handoff,
        b(10, d.projected_handoff),
        "{what} projected_handoff"
    );
    assert_eq!(g.profiled, b(11, d.profiled), "{what} profiled");
    let nullptr = V::Id("nullptr".into());
    let zero = V::Num(0.0);
    check_markers(
        &g.markers,
        ns,
        c.get(12).unwrap_or(&nullptr),
        c.get(13).unwrap_or(&zero),
        what,
    );
    same(
        g.heading_offset,
        n(14, d.heading_offset),
        &format!("{what} heading_offset"),
    );
}

fn check_constraints(r: &Constraints, cpp: &V, what: &str) {
    let c = items(cpp);
    let d = Constraints::DEFAULT;
    let n = |i: usize, default: f64| c.get(i).map(num).unwrap_or(default);
    same(
        r.max_velocity,
        n(0, d.max_velocity),
        &format!("{what} max_velocity"),
    );
    same(
        r.max_acceleration,
        n(1, d.max_acceleration),
        &format!("{what} max_acceleration"),
    );
    same(
        r.max_angular_velocity,
        n(2, d.max_angular_velocity),
        &format!("{what} max_angular_velocity"),
    );
    same(
        r.max_angular_acceleration,
        n(3, d.max_angular_acceleration),
        &format!("{what} max_angular_acceleration"),
    );
    same(
        r.translation_kp,
        n(4, d.translation_kp),
        &format!("{what} translation_kp"),
    );
    same(
        r.rotation_kp,
        n(5, d.rotation_kp),
        &format!("{what} rotation_kp"),
    );
    same(
        r.handoff_radius,
        n(6, d.handoff_radius),
        &format!("{what} handoff_radius"),
    );
    same(
        r.cross_track_kp,
        n(7, d.cross_track_kp),
        &format!("{what} cross_track_kp"),
    );
    same(
        r.min_velocity,
        n(8, d.min_velocity),
        &format!("{what} min_velocity"),
    );
    assert_eq!(
        r.anticipate_speed_caps,
        c.get(9).map(flag).unwrap_or(d.anticipate_speed_caps),
        "{what} anticipate_speed_caps"
    );
    same(
        r.stop_deceleration,
        n(10, d.stop_deceleration),
        &format!("{what} stop_deceleration"),
    );
    same(r.stop_lag, n(11, d.stop_lag), &format!("{what} stop_lag"));
}

fn check_string_array(rust: &[&str], cpp: &[V], what: &str) {
    let cpp: Vec<&str> = cpp.iter().map(text).collect();
    assert_eq!(rust, cpp.as_slice(), "{what}");
}

fn check_routine(info: &RoutineInfo, ns: &Namespace, ri: usize) {
    let what = format!("routine_{ri}");
    assert_eq!(info.name, text(ns.decl("name")), "{what} name");
    same_pose(
        info.start_pose,
        ns.decl("startPose"),
        &format!("{what} startPose"),
    );
    let r = &info.routine;
    let view = items(ns.decl("routine"));
    assert_eq!(r.id, text(&view[0]), "{what} id");
    assert_eq!(r.initial, text(&view[1]), "{what} initial");

    let nodes = ns.array("nodes");
    assert_eq!(r.nodes.len(), nodes.len(), "{what} node count");
    for (i, (n, c)) in r.nodes.iter().zip(nodes).enumerate() {
        let c = items(c);
        let what = format!("{what} node {i} ({})", n.id);
        assert_eq!(n.id, text(&c[0]), "{what} id");
        assert_eq!(format!("{:?}", n.kind), enumerator(&c[1]), "{what} kind");
        check_goal(&n.goal, &c[2], ns, &what);
        same(n.timeout, num(&c[3]), &format!("{what} timeout"));
        assert_eq!(n.action, text(&c[4]), "{what} action");
        check_constraints(&n.constraints, &c[5], &what);
        if id(&c[6]) == "nullptr" {
            assert!(n.during.is_empty() && num(&c[7]) == 0.0, "{what} during");
        } else {
            check_string_array(
                n.during,
                ns.array(id(&c[6]).trim_end_matches(".data")),
                &format!("{what} during"),
            );
        }
        assert_eq!(n.next as f64, num(&c[8]), "{what} next");
        assert_eq!(n.intermediate, flag(&c[9]), "{what} intermediate");
        assert_eq!(
            format!("{:?}", n.on_timeout),
            c.get(10).map(enumerator).unwrap_or("Fail"),
            "{what} on_timeout"
        );
    }

    let transitions = ns.array("transitions");
    assert_eq!(
        r.transitions.len(),
        transitions.len(),
        "{what} transition count"
    );
    assert_eq!(ns.guards.len(), transitions.len(), "{what} guard count");
    for (i, (t, c)) in r.transitions.iter().zip(transitions).enumerate() {
        let c = items(c);
        let what = format!("{what} transition {i} ({})", t.id);
        assert_eq!(
            (t.id, t.from, t.to),
            (text(&c[0]), text(&c[1]), text(&c[2])),
            "{what}"
        );
        assert_eq!(id(&c[3]), format!("guard_{i}"), "{what} guard");
        assert_eq!(
            t.interrupt,
            c.get(4).map(flag).unwrap_or(false),
            "{what} interrupt"
        );
        check_guard(
            Guard::Routine(t.guard.expect("guard")),
            &ns.guards[i],
            &what,
        );
    }

    check_string_array(
        r.signals,
        ns.array("signalKeys"),
        &format!("{what} signalKeys"),
    );
    let preview = ns.array("preview");
    assert_eq!(info.preview.len(), preview.len(), "{what} preview length");
    for (k, (p, c)) in info.preview.iter().zip(preview).enumerate() {
        same_pose(*p, c, &format!("{what} preview {k}"));
    }
}

#[test]
fn field_start_and_routines_match_the_header() {
    let header = read_header();
    let root = &header.root;
    same(
        gen::FIELD_LENGTH,
        num(root.decl("fieldLength")),
        "fieldLength",
    );
    same(gen::FIELD_WIDTH, num(root.decl("fieldWidth")), "fieldWidth");
    same_pose(gen::START_POSE, root.decl("startPose"), "startPose");
    let routines = root.array("routines");
    assert_eq!(gen::ROUTINES.len(), routines.len(), "routine count");
    for (ri, (info, c)) in gen::ROUTINES.iter().zip(routines).enumerate() {
        assert_eq!(id(c), format!("routine_{ri}::info"), "routines order");
        check_routine(info, &header.spaces[&format!("routine_{ri}")], ri);
    }
}

fn check_parts(rust: &[&str], cpp: &[V], what: &str) {
    assert_eq!(rust.len(), cpp.len(), "{what}: part count");
    for (k, (r, c)) in rust.iter().zip(cpp).enumerate() {
        assert_eq!(*r, text(c), "{what}: part {k}");
    }
}

#[test]
fn autonomous_manifest_matches_the_header() {
    let header = read_header();
    let ns = &header.spaces["autonomous"];
    check_parts(
        gen::autonomous::MANIFEST.parts,
        ns.array("manifestParts"),
        "autonomous manifest",
    );
}

// ---------------------------------------------------------------------------------------------
// Machines
// ---------------------------------------------------------------------------------------------

fn check_machine(m: &MachineView, ns: &Namespace, mi: usize) {
    let what = format!("machine_{mi}");
    assert_eq!(m.id, text(ns.decl("id")), "{what} id");
    let view = items(ns.decl("machine"));
    assert_eq!(m.initial, text(&view[1]), "{what} initial");
    assert_eq!(
        m.priority_select,
        view.get(7).map(flag).unwrap_or(false),
        "{what} priority"
    );
    let states: Vec<&str> = m.states.iter().map(|s| s.id).collect();
    let cpp_states: Vec<&str> = ns
        .array("states")
        .iter()
        .map(|s| text(&items(s)[0]))
        .collect();
    assert_eq!(states, cpp_states, "{what} states");

    let transitions = ns.array("transitions");
    assert_eq!(
        m.transitions.len(),
        transitions.len(),
        "{what} transition count"
    );
    assert_eq!(ns.guards.len(), transitions.len(), "{what} guard count");
    for (i, (t, c)) in m.transitions.iter().zip(transitions).enumerate() {
        let c = items(c);
        let what = format!("{what} transition {i} ({})", t.id);
        assert_eq!(
            (t.id, t.from, t.to),
            (text(&c[0]), text(&c[1]), text(&c[2])),
            "{what}"
        );
        assert_eq!(id(&c[3]), format!("guard_{i}"), "{what} guard");
        match c.get(4) {
            Some(data) => check_string_array(
                t.except,
                ns.array(id(data).trim_end_matches(".data")),
                &format!("{what} except"),
            ),
            None => assert!(t.except.is_empty(), "{what} except"),
        }
        check_guard(
            Guard::Machine(t.guard.expect("guard")),
            &ns.guards[i],
            &what,
        );
    }

    let inputs = ns.array("inputs");
    assert_eq!(m.inputs.len(), inputs.len(), "{what} input count");
    for (input, c) in m.inputs.iter().zip(inputs) {
        let c = items(c);
        let what = format!("{what} input {}", input.key);
        assert_eq!(
            (input.key, input.channel),
            (text(&c[0]), text(&c[1])),
            "{what}"
        );
        assert_eq!(
            format!("{:?}", input.input_type),
            enumerator(&c[2]),
            "{what} type"
        );
        assert_eq!(input.event, flag(&c[3]), "{what} event");
        same_signal(
            input.initial,
            signal_value(&c[4]),
            &format!("{what} initial"),
        );
    }
    check_parts(
        m.manifest.parts,
        ns.array("manifestParts"),
        &format!("{what} manifest"),
    );
}

/// The typed API (State, Inputs, Def) against the header's enum, struct and Def.
fn check_typed<D: MachineDef>(
    ns: &Namespace,
    mi: usize,
    set: fn(&mut D::Inputs, &str, SignalValue) -> bool,
) where
    D::Inputs: Clone,
{
    let what = format!("machine_{mi} typed");
    let view = D::view();
    assert_eq!(ns.states.len(), view.states.len(), "{what} State count");
    for (k, s) in view.states.iter().enumerate() {
        let state = D::state_from_index(k).expect("state");
        assert_eq!(D::state_index(state), k, "{what} state index");
        assert_eq!(TypedMachine::<D>::name(state), s.id, "{what} state name");
    }
    assert!(
        D::state_from_index(view.states.len()).is_none(),
        "{what} extra state"
    );

    // Inputs: one field per declared input but stateTime, with the same type and initial value.
    let defaults = D::Inputs::default();
    let field_key: HashMap<&str, &str> = ns
        .keys
        .iter()
        .map(|(k, f)| (f.as_str(), k.as_str()))
        .collect();
    assert_eq!(
        ns.fields.len(),
        ns.keys.len(),
        "{what} Signal covers every field"
    );
    let declared: Vec<&MachineInput> = view
        .inputs
        .iter()
        .filter(|i| i.key != "stateTime")
        .collect();
    assert_eq!(declared.len(), ns.fields.len(), "{what} field count");
    for (ty, field, init) in &ns.fields {
        let key = field_key[field.as_str()];
        let cpp = match ty.as_str() {
            "bool" => SignalValue::Bool(flag(init)),
            "double" => SignalValue::Number(num(init)),
            "std::string" => SignalValue::Str(text(init)),
            other => panic!("{what}: field type {other}"),
        };
        same_signal(
            D::signal(&defaults, key),
            cpp,
            &format!("{what} {key} initial"),
        );
    }
    assert_eq!(
        D::signal(&defaults, "stateTime"),
        SignalValue::None,
        "{what}: stateTime is built in"
    );

    // ClearEvents resets exactly the header's fields.
    let mut changed = defaults.clone();
    for input in &declared {
        let other = match input.initial {
            SignalValue::Bool(b) => SignalValue::Bool(!b),
            SignalValue::Number(n) => SignalValue::Number(n + 1.0),
            _ => SignalValue::Str("changed"),
        };
        assert!(
            set(&mut changed, input.key, other),
            "{what}: set {}",
            input.key
        );
    }
    D::clear_events(&mut changed);
    for (ty, field, _) in &ns.fields {
        let key = field_key[field.as_str()];
        let reset = D::signal(&changed, key) == D::signal(&defaults, key);
        assert_eq!(
            reset,
            ns.cleared.contains(field),
            "{what}: {key} ({ty}) reset by clear_events"
        );
    }

    // Typed guards against the header's Def::Guard cases.
    assert_eq!(ns.cases.len(), view.transitions.len(), "{what} case count");
    let mut rng = Lcg(0xdef);
    for (k, cpp) in ns.cases.iter().enumerate() {
        let mut found = Vec::new();
        literals(cpp, &mut found);
        let wanted = |name: &str| -> Vec<SignalValue<'static>> {
            found
                .iter()
                .filter(|(n, _)| n.trim_start_matches("in.") == name)
                .map(|(_, v)| leak(*v))
                .collect()
        };
        let state_times = (
            wanted("stateTime"),
            candidates(&wanted("stateTime"), Some(InputType::Number)),
        );
        let choices: Vec<(&str, Choice)> = ns
            .fields
            .iter()
            .map(|(ty, field, _)| {
                let ty = match ty.as_str() {
                    "bool" => InputType::Boolean,
                    "double" => InputType::Number,
                    _ => InputType::String,
                };
                (
                    field.as_str(),
                    (wanted(field), candidates(&wanted(field), Some(ty))),
                )
            })
            .collect();
        for _ in 0..2000 {
            let mut inputs = defaults.clone();
            let mut values: HashMap<String, SignalValue<'static>> = HashMap::new();
            for (field, c) in &choices {
                let v = rng.pick(c);
                assert!(set(&mut inputs, field_key[field], v));
                values.insert(field.to_string(), v);
            }
            let SignalValue::Number(state_time) = rng.pick(&state_times) else {
                unreachable!()
            };
            let want = eval_typed(cpp, &values, state_time).unwrap_or(false);
            assert_eq!(
                D::guard(&inputs, k, state_time),
                want,
                "{what} case {k} with {values:?} stateTime {state_time}"
            );
        }
    }
    assert!(
        !D::guard(&defaults, view.transitions.len(), 0.0),
        "{what}: default case"
    );
}

fn eval_typed(
    e: &V,
    fields: &HashMap<String, SignalValue<'static>>,
    state_time: f64,
) -> Option<bool> {
    match e {
        V::Call(f, args) if f == "mayhem::CompareTyped" => {
            let actual = match &args[0] {
                V::Id(name) if name == "stateTime" => SignalValue::Number(state_time),
                V::Id(name) => fields[name.trim_start_matches("in.")],
                V::Brace(_, inner) => fields[id(&inner[0]).trim_start_matches("in.")],
                other => panic!("{other:?}"),
            };
            match (actual, signal_value(&args[2])) {
                (SignalValue::Bool(a), SignalValue::Bool(w)) => {
                    compare_typed_bool(a, op(&args[1]), w)
                }
                (SignalValue::Number(a), SignalValue::Number(w)) => {
                    compare_typed_number(a, op(&args[1]), w)
                }
                (SignalValue::Str(a), SignalValue::Str(w)) => compare_typed_str(a, op(&args[1]), w),
                (a, w) => panic!("CompareTyped({a:?}, {w:?}) does not compile in C++"),
            }
        }
        V::Brace(Some(t), inner) if t == "std::optional<bool>" => Some(flag(&inner[0])),
        V::Call(f, args) if f == "mayhem::Not" => not(eval_typed(&args[0], fields, state_time)),
        V::Call(f, args) if f == "mayhem::All" || f == "mayhem::Any" => {
            let values: Vec<Option<bool>> = items(&args[0])
                .iter()
                .map(|x| eval_typed(x, fields, state_time))
                .collect();
            if f == "mayhem::All" {
                all(&values)
            } else {
                any(&values)
            }
        }
        other => panic!("unknown typed guard {other:?}"),
    }
}

#[test]
fn machines_match_the_header() {
    let header = read_header();
    let machines = header.root.array("machines");
    assert_eq!(gen::MACHINES.len(), machines.len(), "machine count");
    for (mi, (m, c)) in gen::MACHINES.iter().zip(machines).enumerate() {
        assert_eq!(id(c), format!("machine_{mi}::machine"), "machines order");
        check_machine(m, &header.spaces[&format!("machine_{mi}")], mi);
    }
    // Typed API of every machine (add machine_N here when the project gains one).
    macro_rules! typed {
        ($($mi:literal => $m:ident),*) => {{
            let mut covered = 0;
            $(
                check_typed::<gen::$m::Def>(&header.spaces[stringify!($m)], $mi, |i, k, v| i.set_signal(k, v));
                covered += 1;
            )*
            assert_eq!(covered, machines.len(), "list every machine_N in typed!");
        }};
    }
    typed!(0 => machine_0, 1 => machine_1, 2 => machine_2);
    // C++ `namespace Superstructure = machine_0;` aliases exist as snake_case modules.
    assert_eq!(header.aliases.len(), machines.len(), "aliases");
    for (alias, target) in &header.aliases {
        let mi: usize = target.trim_start_matches("machine_").parse().unwrap();
        assert_eq!(gen::MACHINES[mi].id, alias.as_str(), "alias {alias}");
    }
    assert!(std::ptr::eq(
        &gen::superstructure::MACHINE,
        gen::MACHINES[0]
    ));
    assert!(std::ptr::eq(&gen::arm_sequence::MACHINE, gen::MACHINES[1]));
    assert!(std::ptr::eq(&gen::end_effector::MACHINE, gen::MACHINES[2]));
}

#[test]
fn generated_machines_run() {
    // The typed API in use: a station press takes the superstructure to INTAKE_STATION.
    use gen::superstructure::{Machine, State};
    let mut m = Machine::new();
    assert!(m.valid() && m.is(State::Stow));
    m.inputs_mut().enabled = true;
    m.inputs_mut().station_pressed = true;
    m.settle(0.02);
    assert_eq!(m.current(), State::IntakeStation);
    assert!(
        !m.inputs().station_pressed,
        "events reset after the first step"
    );
}

#[test]
fn the_generated_file_is_current() {
    // tools/mayhem/rust_export.py --check, when Python is available (CI runs it directly too).
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    match std::process::Command::new("python3")
        .arg("tools/mayhem/rust_export.py")
        .arg("--check")
        .current_dir(root)
        .output()
    {
        Ok(out) => assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        ),
        Err(e) => eprintln!("python3 not available ({e}); skipped the staleness check"),
    }
}
