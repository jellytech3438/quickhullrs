use crate::{
    QhullFunctions, QhullLibrary,
    ffi::coordT,
    format::{parse_halfspace_intersection, parse_off},
    sys,
};
use std::{
    ffi::{CString, c_char, c_int},
    ptr,
};

unsafe extern "C" {
    fn qhull_context_create() -> *mut sys::qhT;
    fn qhull_context_outfile(qh: *mut sys::qhT) -> *mut sys::FILE;
    fn qhull_context_errfile(qh: *mut sys::qhT) -> *mut sys::FILE;
    fn qhull_context_read_output(
        qh: *mut sys::qhT,
        data: *mut *mut c_char,
        length: *mut usize,
    ) -> c_int;
    fn qhull_context_read_error(
        qh: *mut sys::qhT,
        data: *mut *mut c_char,
        length: *mut usize,
    ) -> c_int;
    fn qhull_context_free_buffer(buffer: *mut c_char);
    fn qhull_context_destroy(qh: *mut sys::qhT);
}

/// Convex hull output. Facet indices refer to entries in `vertices`.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexHull {
    pub dimension: usize,
    pub vertices: Vec<Vec<f64>>,
    pub facets: Vec<Vec<usize>>,
}

/// Error returned while computing a convex hull, Delaunay triangulation,
/// Voronoi diagram, or halfspace intersection.
#[derive(Debug)]
pub enum QhullComputeError {
    InvalidInput(&'static str),
    Qhull {
        source: crate::QhullError,
        message: String,
    },
    Context(String),
    InvalidOutput(String),
}

/// Error returned by [`QhullLibrary::convex_hull`].
pub type ConvexHullError = QhullComputeError;

/// Error returned by [`QhullLibrary::delaunay`].
pub type DelaunayError = QhullComputeError;

/// Error returned by [`QhullLibrary::voronoi`].
pub type VoronoiError = QhullComputeError;

/// Error returned by [`QhullLibrary::halfspace_intersection`].
pub type HalfspaceError = QhullComputeError;

/// Vertices of a halfspace intersection.
#[derive(Clone, Debug, PartialEq)]
pub struct HalfspaceIntersection {
    pub dimension: usize,
    pub vertices: Vec<Vec<f64>>,
}

/// Delaunay simplices, expressed as indices into the original input points.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DelaunayTriangulation {
    pub dimension: usize,
    pub simplices: Vec<Vec<usize>>,
}

/// A Voronoi vertex. Qhull represents the unbounded vertex with a sentinel;
/// this API exposes it explicitly instead of as a coordinate.
#[derive(Clone, Debug, PartialEq)]
pub enum VoronoiVertex {
    Infinity,
    Finite(Vec<f64>),
}

/// One Voronoi ridge shared by two input sites.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VoronoiRidge {
    pub sites: [usize; 2],
    /// Indices into [`VoronoiDiagram::vertices`], including the infinity
    /// vertex where the ridge is unbounded.
    pub vertices: Vec<usize>,
}

/// Voronoi diagram for the input sites.
#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiDiagram {
    pub dimension: usize,
    pub vertices: Vec<VoronoiVertex>,
    /// Regions are in input-site order; each entry lists indices into `vertices`.
    pub regions: Vec<Vec<usize>>,
    pub ridges: Vec<VoronoiRidge>,
}

impl std::fmt::Display for QhullComputeError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidInput(message) => write!(formatter, "invalid Qhull input: {message}"),
            Self::Qhull { source, message } if message.is_empty() => {
                std::fmt::Display::fmt(source, formatter)
            }
            Self::Qhull { source, message } => write!(formatter, "{source}: {message}"),
            Self::Context(message) => {
                write!(formatter, "failed to initialize Qhull context: {message}")
            }
            Self::InvalidOutput(message) => {
                write!(formatter, "invalid output from Qhull: {message}")
            }
        }
    }
}

impl std::error::Error for QhullComputeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Qhull { source, .. } => Some(source),
            _ => None,
        }
    }
}

struct QhullContext<'a> {
    raw: *mut sys::qhT,
    fns: &'a QhullFunctions,
}

impl<'a> QhullContext<'a> {
    fn new(library: &'a QhullLibrary) -> Result<Self, ConvexHullError> {
        let raw = unsafe { qhull_context_create() };
        if raw.is_null() {
            return Err(ConvexHullError::Context(
                "could not allocate Qhull state or temporary streams".into(),
            ));
        }

        let context = Self {
            raw,
            fns: library.fns(),
        };
        unsafe {
            (context.fns.qh_zero)(context.raw, qhull_context_errfile(context.raw));
        }
        Ok(context)
    }

    fn read_stream(
        &self,
        read: unsafe extern "C" fn(*mut sys::qhT, *mut *mut c_char, *mut usize) -> c_int,
    ) -> Result<String, ConvexHullError> {
        let mut buffer = ptr::null_mut();
        let mut length = 0;
        let result = unsafe { read(self.raw, &mut buffer, &mut length) };
        if result != 0 || buffer.is_null() {
            return Err(ConvexHullError::Context(
                "could not read Qhull output stream".into(),
            ));
        }

        let output = unsafe {
            String::from_utf8_lossy(std::slice::from_raw_parts(buffer.cast::<u8>(), length))
                .into_owned()
        };
        unsafe { qhull_context_free_buffer(buffer) };
        Ok(output)
    }

    fn read_output(&self) -> Result<String, ConvexHullError> {
        self.read_stream(qhull_context_read_output)
    }

    fn read_error(&self) -> Result<String, ConvexHullError> {
        self.read_stream(qhull_context_read_error)
    }
}

impl Drop for QhullContext<'_> {
    fn drop(&mut self) {
        unsafe {
            // qh_ALL is True (1) in libqhull_r.h, so !qh_ALL is the documented
            // value for releasing long memory before freeing the short-memory pool.
            (self.fns.qh_freeqhull)(self.raw, 0);
            let mut curlong = 0;
            let mut totlong = 0;
            (self.fns.qh_memfreeshort)(self.raw, &mut curlong, &mut totlong);
            qhull_context_destroy(self.raw);
        }
    }
}

impl QhullLibrary {
    /// Computes a convex hull from flat, row-major point coordinates.
    ///
    /// Facet indices in the result refer to `ConvexHull::vertices`. Qhull headers
    /// used to build this crate must match the runtime library version.
    pub fn convex_hull(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<ConvexHull, ConvexHullError> {
        validate_points(points, dimension)?;
        let output = self.run_qhull(points, dimension, "qhull o")?;
        parse_off(&output)
    }

    /// Computes a Delaunay triangulation of flat, row-major point coordinates.
    ///
    /// Each simplex contains `dimension + 1` indices into the original input
    /// point array. Degenerate input sets are reported as Qhull errors.
    pub fn delaunay(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<DelaunayTriangulation, DelaunayError> {
        validate_points(points, dimension)?;
        let output = self.run_qhull(points, dimension, "qhull d Qt i")?;
        let simplices =
            crate::format::parse_delaunay(&output, dimension, points.len() / dimension)?;

        Ok(DelaunayTriangulation {
            dimension,
            simplices,
        })
    }

    /// Computes the Voronoi diagram for flat, row-major input-site coordinates.
    ///
    /// Regions are in input-site order. Unbounded regions reference the
    /// [`VoronoiVertex::Infinity`] vertex. Ridge site and vertex indices are
    /// zero-based.
    pub fn voronoi(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<VoronoiDiagram, VoronoiError> {
        validate_points(points, dimension)?;
        let output = self.run_qhull(points, dimension, "qhull v o Fv")?;
        crate::format::parse_voronoi(&output, dimension, points.len() / dimension)
    }

    /// Intersects halfspaces of the form `normal * x + offset <= 0`.
    ///
    /// `halfspaces` is a flat, row-major array with `dimension + 1` values per
    /// halfspace: the normal coefficients followed by the offset. `feasible_point`
    /// must be strictly inside the intersection. This computes bounded
    /// intersections; empty, unbounded, or degenerate results are reported by Qhull.
    pub fn halfspace_intersection(
        &self,
        halfspaces: &[coordT],
        dimension: usize,
        feasible_point: &[coordT],
    ) -> Result<HalfspaceIntersection, HalfspaceError> {
        if dimension < 2 {
            return Err(QhullComputeError::InvalidInput(
                "dimension must be at least 2",
            ));
        }
        if feasible_point.len() != dimension {
            return Err(QhullComputeError::InvalidInput(
                "feasible point coordinate count must equal dimension",
            ));
        }
        let row_width = dimension
            .checked_add(1)
            .ok_or(QhullComputeError::InvalidInput("dimension is too large"))?;
        if halfspaces.len() % row_width != 0 {
            return Err(QhullComputeError::InvalidInput(
                "halfspace coordinate count must be divisible by dimension + 1",
            ));
        }
        let halfspace_count = halfspaces.len() / row_width;
        if halfspace_count <= dimension {
            return Err(QhullComputeError::InvalidInput(
                "provide at least dimension + 1 halfspaces",
            ));
        }
        if halfspaces
            .iter()
            .chain(feasible_point)
            .any(|coordinate| !coordinate.is_finite())
        {
            return Err(QhullComputeError::InvalidInput(
                "halfspaces and feasible point must contain only finite coordinates",
            ));
        }

        let feasible_point_argument = feasible_point
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join(",");
        let command = format!("qhull H{feasible_point_argument} Fp");
        let output = self.run_qhull_with_count(halfspaces, row_width, halfspace_count, &command)?;
        parse_halfspace_intersection(&output, dimension)
    }

    fn run_qhull(
        &self,
        points: &[coordT],
        dimension: usize,
        command_text: &str,
    ) -> Result<String, QhullComputeError> {
        let point_count = points.len() / dimension;
        self.run_qhull_with_count(points, dimension, point_count, command_text)
    }

    fn run_qhull_with_count(
        &self,
        points: &[coordT],
        dimension: usize,
        point_count: usize,
        command_text: &str,
    ) -> Result<String, QhullComputeError> {
        let dimension = c_int::try_from(dimension).map_err(|_| {
            QhullComputeError::InvalidInput("dimension exceeds Qhull's integer range")
        })?;
        let point_count = c_int::try_from(point_count).map_err(|_| {
            QhullComputeError::InvalidInput("point count exceeds Qhull's integer range")
        })?;

        let context = QhullContext::new(self)?;
        let mut coordinates = points.to_vec();
        let mut command = CString::new(command_text)
            .map_err(|_| QhullComputeError::InvalidInput("Qhull command contains a NUL byte"))?
            .into_bytes_with_nul();
        let exitcode = unsafe {
            (self.fns().qh_new_qhull)(
                context.raw,
                dimension,
                point_count,
                coordinates.as_mut_ptr(),
                0,
                command.as_mut_ptr().cast(),
                qhull_context_outfile(context.raw),
                qhull_context_errfile(context.raw),
            )
        };

        if exitcode != 0 {
            return Err(QhullComputeError::Qhull {
                source: crate::QhullError::from_exitcode(exitcode),
                message: context.read_error()?,
            });
        }

        context.read_output()
    }
}

fn validate_points(points: &[coordT], dimension: usize) -> Result<(), QhullComputeError> {
    if dimension < 2 {
        return Err(QhullComputeError::InvalidInput(
            "dimension must be at least 2",
        ));
    }
    if points.len() % dimension != 0 {
        return Err(QhullComputeError::InvalidInput(
            "coordinate count must be divisible by dimension",
        ));
    }
    if points.len() / dimension <= dimension {
        return Err(QhullComputeError::InvalidInput(
            "provide at least dimension + 1 points",
        ));
    }
    if points.iter().any(|coordinate| !coordinate.is_finite()) {
        return Err(QhullComputeError::InvalidInput(
            "coordinates must all be finite",
        ));
    }
    Ok(())
}
