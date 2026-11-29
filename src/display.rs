use libloading::Error as LibloadingError;
use std::{
    error::Error,
    ffi::c_int,
    fmt::{Debug, Display, Error as FmtError, Formatter},
};

use crate::fns::QhullFunctions;

impl Debug for QhullFunctions {
    fn fmt(&self, f: &mut Formatter<'_>) -> Result<(), FmtError> {
        f.debug_struct("QhullFunctions")
            .field("qh_zero", &(self.qh_zero as usize))
            .field("qh_new_qhull", &(self.qh_new_qhull as usize))
            .field("qh_freeqhull", &(self.qh_freeqhull as usize))
            .field("qh_memfreeshort", &(self.qh_memfreeshort as usize))
            .field("qh_qhull", &(self.qh_qhull as usize))
            .field("qh_check_output", &(self.qh_check_output as usize))
            .field("qh_produce_output", &(self.qh_produce_output as usize))
            .field("qh_getarea", &(self.qh_getarea as usize))
            .finish()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QhullError {
    /// `qh_ERRinput (1)`: input data or options are inconsistent.
    Input,
    /// `qh_ERRsingular (2)`: the input point set is singular.
    Singular,
    /// `qh_ERRprec (3)`: a floating-point precision error occurred.
    Precision,
    /// `qh_ERRmem (4)`: memory allocation failed.
    Memory,
    /// `qh_ERRqhull (5)`: Qhull encountered an internal error.
    Internal,
    /// An unrecognized Qhull error code.
    Other(c_int),
}

impl QhullError {
    pub fn from_exitcode(code: c_int) -> Self {
        match code {
            1 => Self::Input,
            2 => Self::Singular,
            3 => Self::Precision,
            4 => Self::Memory,
            5 => Self::Internal,
            other => Self::Other(other),
        }
    }
}

impl Error for QhullError {}

impl Display for QhullError {
    fn fmt(&self, f: &mut Formatter<'_>) -> Result<(), FmtError> {
        match self {
            Self::Input => write!(f, "qhull input inconsistency error (qh_ERRinput)"),
            Self::Singular => write!(f, "qhull singular input error (qh_ERRsingular)"),
            Self::Precision => write!(f, "qhull precision error (qh_ERRprec)"),
            Self::Memory => write!(f, "qhull insufficient memory error (qh_ERRmem)"),
            Self::Internal => write!(f, "qhull internal error (qh_ERRqhull)"),
            Self::Other(code) => write!(f, "qhull returned error code {code}"),
        }
    }
}

#[derive(Debug)]
pub enum LoadingError {
    /// The Qhull shared library could not be opened.
    LibraryLoadFailure(LibloadingError),
    /// A required Qhull symbol could not be found.
    SymbolLoadFailure {
        symbol: &'static str,
        source: LibloadingError,
    },
    /// Qhull returned an error during initialization or execution.
    QhullError(QhullError),
}

impl Error for LoadingError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::LibraryLoadFailure(error) => Some(error),
            Self::SymbolLoadFailure { source, .. } => Some(source),
            Self::QhullError(error) => Some(error),
        }
    }
}

impl Display for LoadingError {
    fn fmt(&self, f: &mut Formatter<'_>) -> Result<(), FmtError> {
        match self {
            Self::LibraryLoadFailure(_) => write!(f, "failed to load the Qhull shared library"),
            Self::SymbolLoadFailure { symbol, .. } => {
                write!(f, "failed to load required Qhull symbol `{symbol}`")
            }
            Self::QhullError(error) => write!(f, "a Qhull runtime error occurred: {error}"),
        }
    }
}

impl From<QhullError> for LoadingError {
    fn from(error: QhullError) -> Self {
        Self::QhullError(error)
    }
}

#[cfg(test)]
mod tests {
    use super::QhullError;

    #[test]
    fn maps_qhull_exit_codes() {
        assert_eq!(QhullError::from_exitcode(1), QhullError::Input);
        assert_eq!(QhullError::from_exitcode(2), QhullError::Singular);
        assert_eq!(QhullError::from_exitcode(3), QhullError::Precision);
        assert_eq!(QhullError::from_exitcode(4), QhullError::Memory);
        assert_eq!(QhullError::from_exitcode(5), QhullError::Internal);
        assert_eq!(QhullError::from_exitcode(-1), QhullError::Other(-1));
    }
}
