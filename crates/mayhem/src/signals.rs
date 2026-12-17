//! Typed, fail-closed guard inputs shared by AutoRunner and StateMachine (`mayhem/signals.hpp`).

/// A guard input: missing (`None`, C++ `std::monostate`), a boolean, a number or a string.
/// Strings borrow (C++ `std::string_view`): they must stay valid while guards run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SignalValue<'a> {
    /// Missing (C++ `std::monostate`): every comparison with it fails closed.
    #[default]
    None,
    Bool(bool),
    Number(f64),
    Str(&'a str),
}

impl<'a> SignalValue<'a> {
    /// The C++ variant index (0 monostate, 1 bool, 2 double, 3 string_view).
    pub fn index(&self) -> usize {
        match self {
            SignalValue::None => 0,
            SignalValue::Bool(_) => 1,
            SignalValue::Number(_) => 2,
            SignalValue::Str(_) => 3,
        }
    }
}

impl From<bool> for SignalValue<'_> {
    fn from(v: bool) -> Self {
        SignalValue::Bool(v)
    }
}
impl From<f64> for SignalValue<'_> {
    fn from(v: f64) -> Self {
        SignalValue::Number(v)
    }
}
impl<'a> From<&'a str> for SignalValue<'a> {
    fn from(v: &'a str) -> Self {
        SignalValue::Str(v)
    }
}

/// Comparison of a guard input with a wanted value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompareOp {
    Eq,
    Gt,
    Lt,
}

/// Missing (None), mismatched, or non-finite inputs return None, and a guard treats None as
/// false, including under Not.
pub fn compare(actual: SignalValue, op: CompareOp, wanted: SignalValue) -> Option<bool> {
    if actual.index() == 0 || actual.index() != wanted.index() {
        return None;
    }
    if let (SignalValue::Number(a), SignalValue::Number(w)) = (actual, wanted) {
        if !a.is_finite() || !w.is_finite() {
            return None;
        }
    }
    if op == CompareOp::Eq {
        return Some(actual == wanted);
    }
    match (actual, wanted) {
        (SignalValue::Number(a), SignalValue::Number(w)) => {
            Some(if op == CompareOp::Gt { a > w } else { a < w })
        }
        _ => None,
    }
}

/// Typed comparisons for generated typed machines (guards read an Inputs struct directly). Same
/// rules as [`compare`]: Gt/Lt only on numbers, a non-finite number is missing (None). The C++
/// overloads `CompareTyped(bool|double|string_view, ...)` are `compare_typed_bool`,
/// `compare_typed_number` and `compare_typed_str`.
pub fn compare_typed_bool(actual: bool, op: CompareOp, wanted: bool) -> Option<bool> {
    if op != CompareOp::Eq {
        return None;
    }
    Some(actual == wanted)
}
/// See [`compare_typed_bool`].
pub fn compare_typed_number(actual: f64, op: CompareOp, wanted: f64) -> Option<bool> {
    if !actual.is_finite() || !wanted.is_finite() {
        return None;
    }
    Some(match op {
        CompareOp::Eq => actual == wanted,
        CompareOp::Gt => actual > wanted,
        CompareOp::Lt => actual < wanted,
    })
}
/// See [`compare_typed_bool`].
pub fn compare_typed_str(actual: &str, op: CompareOp, wanted: &str) -> Option<bool> {
    if op != CompareOp::Eq {
        return None;
    }
    Some(actual == wanted)
}

/// Logical not; a missing value stays missing.
pub fn not(value: Option<bool>) -> Option<bool> {
    value.map(|v| !v)
}

/// True when every value is true; false as soon as one is known false; otherwise (some missing)
/// missing.
pub fn all(values: &[Option<bool>]) -> Option<bool> {
    let mut missing = false;
    for v in values {
        if *v == Some(false) {
            return Some(false);
        }
        if v.is_none() {
            missing = true;
        }
    }
    if missing {
        None
    } else {
        Some(true)
    }
}

/// True as soon as one value is true; false when every value is false; otherwise missing.
pub fn any(values: &[Option<bool>]) -> Option<bool> {
    let mut missing = false;
    for v in values {
        if *v == Some(true) {
            return Some(true);
        }
        if v.is_none() {
            missing = true;
        }
    }
    if missing {
        None
    } else {
        Some(false)
    }
}

/// Anything generated guards can read. Strings must stay valid while guards run.
pub trait SignalSource {
    /// The input called `key`, or [`SignalValue::None`] when unknown.
    fn signal(&self, _key: &str) -> SignalValue<'_> {
        SignalValue::None
    }
}

/// The type of a declared manifest input.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum InputType {
    #[default]
    Boolean,
    Number,
    String,
}

/// One declared manifest input, exported with each MachineView: what observers log (to
/// `channel`, or Mayhem/States/<machine>/inputs/<key> when empty) and which inputs are one-shot
/// events (true only for the first step of a loop; StateMachine::settle hides them on later
/// steps and typed machines reset them to `initial` after that step).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MachineInput {
    pub key: &'static str,
    pub channel: &'static str,
    /// C++ `type` (a Rust keyword).
    pub input_type: InputType,
    pub event: bool,
    pub initial: SignalValue<'static>,
}

/// A manifest JSON split into literal-sized chunks (MSVC rejects literals over 64 KB).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ManifestView<'a> {
    pub parts: &'a [&'a str],
}

impl ManifestView<'_> {
    pub fn empty(&self) -> bool {
        self.parts.is_empty()
    }
    /// The whole manifest. Allocates; call during initialization, not in the control loop.
    pub fn text(&self) -> String {
        self.parts.concat()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_inputs_fail_closed_even_through_not() {
        assert!(!not(compare(SignalValue::None, CompareOp::Eq, true.into())).unwrap_or(false));
        assert!(!not(compare(
            SignalValue::Number(f64::NAN),
            CompareOp::Gt,
            1.0.into()
        ))
        .unwrap_or(false));
        // Mismatched types are missing, not false.
        assert_eq!(compare(1.0.into(), CompareOp::Eq, true.into()), None);
        // Gt/Lt only on numbers.
        assert_eq!(compare("a".into(), CompareOp::Gt, "b".into()), None);
        assert_eq!(compare(2.0.into(), CompareOp::Gt, 1.0.into()), Some(true));
        assert_eq!(compare("a".into(), CompareOp::Eq, "a".into()), Some(true));
    }

    #[test]
    fn all_any_missing() {
        assert_eq!(all(&[Some(true), None]), None);
        assert_eq!(all(&[None, Some(false)]), Some(false));
        assert_eq!(any(&[None, Some(true)]), Some(true));
        assert_eq!(any(&[Some(false), None]), None);
        assert_eq!(any(&[Some(false)]), Some(false));
        assert_eq!(compare_typed_number(f64::NAN, CompareOp::Gt, 5.0), None);
        assert_eq!(compare_typed_bool(true, CompareOp::Gt, true), None);
    }
}
