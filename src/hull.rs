use crate::{
    QhullFunctions, QhullLibrary,
    ffi::coordT,
    format::{parse_convex_hull_metadata, parse_halfspace_intersection, parse_off_prefix},
    sys,
};
use std::{
    ffi::{CString, c_char, c_int, c_void},
    ptr,
};

unsafe extern "C" {
    fn qhull_context_create() -> *mut sys::qhT;
    fn qhull_context_outfile(qh: *mut sys::qhT) -> *mut sys::FILE;
    fn qhull_context_errfile(qh: *mut sys::qhT) -> *mut sys::FILE;
    fn qhull_context_facet_list(qh: *mut sys::qhT) -> *mut c_void;
    fn qhull_context_read_area_volume(
        qh: *mut sys::qhT,
        area: *mut coordT,
        volume: *mut coordT,
    ) -> c_int;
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
    /// Outward-facing unit normal for each facet. Rows align with `facets`.
    pub facet_normals: Vec<Vec<f64>>,
    /// Offset in `normal · point + offset = 0`. Rows align with `facets`.
    pub facet_offsets: Vec<f64>,
    /// Adjacent facet indices for each facet.
    pub facet_neighbors: Vec<Vec<usize>>,
    /// Incident facet indices for each input point, including empty entries
    /// for interior points.
    pub point_facets: Vec<Vec<usize>>,
    /// Total facet area reported by Qhull.
    pub surface_area: f64,
    /// Enclosed volume reported by Qhull (area for 2D hulls).
    pub volume: f64,
}

/// Precision and input-joggling options shared by Qhull calculations.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct QhullOptions {
    /// Add random perturbation using `QJ`; `Some(0.0)` requests Qhull's default
    /// perturbation, and a positive value sets the maximum perturbation.
    pub joggle: Option<f64>,
    /// Request exact facet merging with `Qx`.
    pub exact_merges: bool,
    /// Set Qhull's maximum roundoff error with `E`.
    pub max_roundoff: Option<f64>,
}

/// Options for convex-hull construction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConvexHullOptions {
    /// Triangulate non-simplicial facets with Qhull's `Qt` option.
    pub triangulate: bool,
    pub qhull: QhullOptions,
}

/// Options for Delaunay triangulation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DelaunayOptions {
    /// Compute the furthest-site triangulation using `Qu`.
    pub furthest_site: bool,
    pub qhull: QhullOptions,
}

/// Options for Voronoi-diagram construction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VoronoiOptions {
    /// Compute the furthest-site Voronoi diagram using `Qu`.
    pub furthest_site: bool,
    pub qhull: QhullOptions,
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

    fn read_area_volume(&self) -> Result<(coordT, coordT), ConvexHullError> {
        let mut area = 0.0;
        let mut volume = 0.0;
        let result = unsafe { qhull_context_read_area_volume(self.raw, &mut area, &mut volume) };
        if result != 0 || !area.is_finite() || !volume.is_finite() {
            return Err(ConvexHullError::Context(
                "Qhull did not produce finite area and volume values".into(),
            ));
        }
        Ok((area, volume))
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
        self.convex_hull_with_options(points, dimension, &ConvexHullOptions::default())
    }

    /// Computes a convex hull and returns its area, volume, facet normals,
    /// facet neighbors, and input-point incidence.
    pub fn convex_hull_with_options(
        &self,
        points: &[coordT],
        dimension: usize,
        options: &ConvexHullOptions,
    ) -> Result<ConvexHull, ConvexHullError> {
        validate_points(points, dimension)?;
        validate_qhull_options(&options.qhull)?;
        let mut arguments = vec!["o", "n", "Fn", "FN"];
        if options.triangulate {
            arguments.push("Qt");
        }
        let options = precision_options(&options.qhull);
        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(options);
        let command = format!("qhull {}", owned_arguments.join(" "));

        let (output, surface_area, volume) = self.run_qhull_with_count_and_area(
            points,
            dimension,
            points.len() / dimension,
            &command,
        )?;
        let (mut hull, _) = parse_off_prefix(&output)?;
        let metadata = parse_convex_hull_metadata(&output, &hull, points.len() / dimension)?;
        hull.facet_normals = metadata.facet_normals;
        hull.facet_offsets = metadata.facet_offsets;
        hull.facet_neighbors = metadata.facet_neighbors;
        hull.point_facets = metadata.point_facets;
        hull.surface_area = surface_area;
        hull.volume = volume;
        Ok(hull)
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
        self.delaunay_with_options(points, dimension, &DelaunayOptions::default())
    }

    /// Computes a Delaunay triangulation with furthest-site, triangulation,
    /// and precision options.
    pub fn delaunay_with_options(
        &self,
        points: &[coordT],
        dimension: usize,
        options: &DelaunayOptions,
    ) -> Result<DelaunayTriangulation, DelaunayError> {
        validate_points(points, dimension)?;
        validate_qhull_options(&options.qhull)?;
        let mut arguments = vec!["d"];
        if options.furthest_site {
            arguments.push("Qu");
        }
        arguments.push("Qt");
        arguments.push("i");
        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(precision_options(&options.qhull));
        let command = format!("qhull {}", owned_arguments.join(" "));
        let output = self.run_qhull(points, dimension, &command)?;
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
        self.voronoi_with_options(points, dimension, &VoronoiOptions::default())
    }

    /// Computes a Voronoi diagram with furthest-site and precision options.
    pub fn voronoi_with_options(
        &self,
        points: &[coordT],
        dimension: usize,
        options: &VoronoiOptions,
    ) -> Result<VoronoiDiagram, VoronoiError> {
        validate_points(points, dimension)?;
        validate_qhull_options(&options.qhull)?;
        let mut arguments = vec!["v"];
        if options.furthest_site {
            arguments.push("Qu");
        }
        arguments.extend(["o", "Fv"]);
        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(precision_options(&options.qhull));
        let command = format!("qhull {}", owned_arguments.join(" "));
        let output = self.run_qhull(points, dimension, &command)?;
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
        self.halfspace_intersection_with_options(
            halfspaces,
            dimension,
            feasible_point,
            &QhullOptions::default(),
        )
    }

    /// Intersects halfspaces with configurable Qhull precision options.
    pub fn halfspace_intersection_with_options(
        &self,
        halfspaces: &[coordT],
        dimension: usize,
        feasible_point: &[coordT],
        options: &QhullOptions,
    ) -> Result<HalfspaceIntersection, HalfspaceError> {
        if dimension < 2 {
            return Err(QhullComputeError::InvalidInput(
                "dimension must be at least 2",
            ));
        }
        validate_qhull_options(options)?;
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
        let mut arguments = vec![format!("H{feasible_point_argument}"), "Fp".to_string()];
        arguments.extend(precision_options(options));
        let command = format!("qhull {}", arguments.join(" "));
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
        self.run_qhull_internal(points, dimension, point_count, command_text, false)
            .map(|(output, _)| output)
    }

    fn run_qhull_with_count_and_area(
        &self,
        points: &[coordT],
        dimension: usize,
        point_count: usize,
        command_text: &str,
    ) -> Result<(String, coordT, coordT), QhullComputeError> {
        let (output, measures) =
            self.run_qhull_internal(points, dimension, point_count, command_text, true)?;
        let (area, volume) = measures.ok_or_else(|| {
            QhullComputeError::Context("Qhull area calculation was not performed".into())
        })?;
        Ok((output, area, volume))
    }

    fn run_qhull_internal(
        &self,
        points: &[coordT],
        dimension: usize,
        point_count: usize,
        command_text: &str,
        calculate_area: bool,
    ) -> Result<(String, Option<(coordT, coordT)>), QhullComputeError> {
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

        let measures = if calculate_area {
            unsafe {
                (self.fns().qh_getarea)(context.raw, qhull_context_facet_list(context.raw));
            }
            Some(context.read_area_volume()?)
        } else {
            None
        };
        Ok((context.read_output()?, measures))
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

fn validate_qhull_options(options: &QhullOptions) -> Result<(), QhullComputeError> {
    if options
        .joggle
        .is_some_and(|value| !value.is_finite() || value < 0.0)
    {
        return Err(QhullComputeError::InvalidInput(
            "joggle magnitude must be finite and non-negative",
        ));
    }
    if options
        .max_roundoff
        .is_some_and(|value| !value.is_finite() || value <= 0.0)
    {
        return Err(QhullComputeError::InvalidInput(
            "maximum roundoff must be finite and greater than zero",
        ));
    }
    if options.joggle.is_some() && options.exact_merges {
        return Err(QhullComputeError::InvalidInput(
            "joggled input and exact facet merging cannot be enabled together",
        ));
    }
    Ok(())
}

fn precision_options(options: &QhullOptions) -> Vec<String> {
    let mut arguments = Vec::new();
    if let Some(magnitude) = options.joggle {
        if magnitude == 0.0 {
            arguments.push("QJ".to_string());
        } else {
            arguments.push(format!("QJ{magnitude}"));
        }
    }
    if options.exact_merges {
        arguments.push("Qx".to_string());
    }
    if let Some(max_roundoff) = options.max_roundoff {
        arguments.push(format!("E{max_roundoff}"));
    }
    arguments
}

#[cfg(test)]
mod tests {
    use super::{QhullOptions, precision_options, validate_qhull_options};

    #[test]
    fn builds_precision_option_arguments() {
        let options = QhullOptions {
            joggle: Some(0.25),
            exact_merges: false,
            max_roundoff: Some(1e-6),
        };
        assert_eq!(precision_options(&options), vec!["QJ0.25", "E0.000001"]);
        assert!(validate_qhull_options(&options).is_ok());
    }

    #[test]
    fn rejects_incompatible_or_invalid_precision_options() {
        assert!(
            validate_qhull_options(&QhullOptions {
                joggle: Some(0.0),
                exact_merges: true,
                max_roundoff: None,
            })
            .is_err()
        );
        assert!(
            validate_qhull_options(&QhullOptions {
                joggle: None,
                exact_merges: false,
                max_roundoff: Some(0.0),
            })
            .is_err()
        );
    }
}
