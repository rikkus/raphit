//! Error type shared by all layout implementations.

use std::fmt;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LayoutError {
    /// The graph violates a precondition (invalid indices, empty id, ...).
    InvalidInput(String),
    /// A tree layout was requested for a graph that is not a forest.
    NotTree(String),
    /// The series-parallel layouter cannot decompose the directed graph.
    NotSeriesParallel(String),
    /// A table/tabular precondition failed (dimensions, missing table, cells).
    InvalidTable(String),
    /// The requested option combination is impossible.
    InvalidOptions(String),
    /// A fixed/selected element would have to move or overlap.
    FixedElementConflict(String),
    /// The input contains no movable nodes/edges for the requested operation.
    NothingToDo(String),
    /// The graph is too large or numerically degenerate for a particular stage.
    Numerical(String),
}

impl LayoutError {
    pub fn invalid_input(msg: impl Into<String>) -> Self {
        LayoutError::InvalidInput(msg.into())
    }
    pub fn not_tree(msg: impl Into<String>) -> Self {
        LayoutError::NotTree(msg.into())
    }
    pub fn not_series_parallel(msg: impl Into<String>) -> Self {
        LayoutError::NotSeriesParallel(msg.into())
    }
    pub fn invalid_table(msg: impl Into<String>) -> Self {
        LayoutError::InvalidTable(msg.into())
    }
    pub fn invalid_options(msg: impl Into<String>) -> Self {
        LayoutError::InvalidOptions(msg.into())
    }
    pub fn numerical(msg: impl Into<String>) -> Self {
        LayoutError::Numerical(msg.into())
    }

    pub fn kind_str(&self) -> &'static str {
        match self {
            LayoutError::InvalidInput(_) => "invalid_input",
            LayoutError::NotTree(_) => "not_tree",
            LayoutError::NotSeriesParallel(_) => "not_series_parallel",
            LayoutError::InvalidTable(_) => "invalid_table",
            LayoutError::InvalidOptions(_) => "invalid_options",
            LayoutError::FixedElementConflict(_) => "fixed_element_conflict",
            LayoutError::NothingToDo(_) => "nothing_to_do",
            LayoutError::Numerical(_) => "numerical",
        }
    }
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let msg = match self {
            LayoutError::InvalidInput(s)
            | LayoutError::NotTree(s)
            | LayoutError::NotSeriesParallel(s)
            | LayoutError::InvalidTable(s)
            | LayoutError::InvalidOptions(s)
            | LayoutError::FixedElementConflict(s)
            | LayoutError::NothingToDo(s)
            | LayoutError::Numerical(s) => s,
        };
        write!(f, "{}: {}", self.kind_str(), msg)
    }
}

impl std::error::Error for LayoutError {}

pub type LayoutResult<T> = Result<T, LayoutError>;
