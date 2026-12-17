//! `utils/EdgeDetector.h`.

/// Rising and falling edges of a condition sampled once per loop (button presses, mode changes).
/// The first sample is never an edge: take one at startup so a button already held then does not
/// count as a press.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EdgeDetector {
    value: bool,
    sampled: bool,
    rose: bool,
    fell: bool,
}

impl EdgeDetector {
    pub fn new() -> Self {
        Self::default()
    }
    /// Samples `value`; returns true on a rising edge.
    pub fn update(&mut self, value: bool) -> bool {
        self.rose = self.sampled && value && !self.value;
        self.fell = self.sampled && !value && self.value;
        self.value = value;
        self.sampled = true;
        self.rose
    }
    pub fn get(&self) -> bool {
        self.value
    }
    pub fn rose(&self) -> bool {
        self.rose
    }
    pub fn fell(&self) -> bool {
        self.fell
    }
}
