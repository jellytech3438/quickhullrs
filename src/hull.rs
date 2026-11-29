use crate::{
    QhullFunctions, QhullLibrary,
    ffi::coordT,
    format::{
        parse_convex_hull_metadata, parse_direct_hull_metadata, parse_halfspace_intersection,
    },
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
    fn qhull_context_read_direct_hull_metadata(
        qh: *mut sys::qhT,
        data: *mut *mut c_char,
        length: *mut usize,
    ) -> c_int;
    fn qhull_context_free_direct_hull_metadata(buffer: *mut c_char);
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
    /// Adjacent facet indices. Negative values identify unprinted facets
    /// by negated Qhull facet ID when `Pg`/`QVn` filtering is active.
    pub facet_neighbors: Vec<Vec<isize>>,
    /// Incident facet indices for each input point, including empty entries
    /// for interior points.
    pub point_facets: Vec<Vec<usize>>,
    /// Total facet area reported by Qhull.
    pub surface_area: f64,
    /// Enclosed volume reported by Qhull (area for 2D hulls).
    pub volume: f64,
    /// Qhull facet identifiers. IDs align with `facets` and are distinct from
    /// the facet indices used in Rust vectors.
    pub facet_identifiers: Vec<usize>,
    /// Added-point triangulation coordinates produced by Qhull's `Ft` output.
    pub triangulated_vertices: Vec<Vec<f64>>,
    /// Facets of the triangulated hull. Indices refer to
    /// `triangulated_vertices`.
    pub triangulated_facets: Vec<Vec<usize>>,
    pub triangulated_edge_count: usize,
    /// Area of each facet. Rows align with `facets`.
    pub facet_areas: Vec<f64>,
    /// Qhull centrum point of each facet. Rows align with `facets`.
    pub facet_centrums: Vec<Vec<f64>>,
    /// Inner plane below all vertices for each facet.
    pub facet_inner_planes: Vec<FacetPlane>,
    /// Outer plane above all points for each facet.
    pub facet_outer_planes: Vec<FacetPlane>,
    /// Points assigned to each facet by `Qc`/`Qi` (`Fc`). Rows align with facets.
    pub facet_assigned_points: Vec<Vec<usize>>,
}

/// Tracing and verification options for Qhull's `T` options.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct QhullTraceOptions {
    pub trace_level: Option<i32>,
    pub annotate_output: bool,
    pub stop_after_vertex: Option<i32>,
    pub stop_after_cone_point: Option<i32>,
    pub check_consistency: bool,
    pub flush_output: bool,
    pub progress_after_facets: Option<i32>,
    pub nth_merge_trace: Option<i32>,
    pub trace_point: Option<i32>,
    pub rerun_count: Option<i32>,
    pub collect_statistics: bool,
    pub verify: bool,
}

/// A normal-coordinate filter for `Pdk:n` or `PDk:n`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FacetNormalFilter {
    pub coordinate: usize,
    pub threshold: f64,
}

/// Precision, merge, filtering, print, and runtime options shared by calculations.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct QhullOptions {
    /// Add random perturbation using `QJ`; `Some(0.0)` requests Qhull's default
    /// perturbation, and a positive value sets the maximum perturbation.
    pub joggle: Option<f64>,
    /// Request exact facet merging with `Qx`.
    pub exact_merges: bool,
    /// Set Qhull's maximum roundoff error with `E`.
    pub max_roundoff: Option<f64>,
    /// Randomly rotate input points with `QRn`. Negative values omit rotation;
    /// zero uses time as the seed and positive values use that seed.
    pub random_rotation: Option<i32>,
    /// Keep coplanar points with their nearest facet (`Qc`).
    pub keep_coplanar: bool,
    /// Keep interior points with their nearest facet (`Qi`).
    pub keep_interior: bool,
    /// Select facets that include this input point for `Qg`/`Pg`/`QVn`.
    pub good_facet_point: Option<i32>,
    /// Print only good facets (`Pg`).
    pub print_good_facets: bool,
    /// Print neighbors of good facets (`PG`).
    pub print_good_neighbors: bool,
    /// Force output despite precision problems (`Po`).
    pub force_output: bool,
    /// Suppress precision-problem reports (`Pp`).
    pub suppress_precision_errors: bool,
    /// Pre-merging centrum radius (`C-n`).
    pub premerge_centrum: Option<f64>,
    /// Post-merging centrum radius (`Cn`).
    pub postmerge_centrum: Option<f64>,
    /// Pre-merging maximum angle cosine (`A-n`).
    pub premerge_max_angle: Option<f64>,
    /// Post-merging maximum angle cosine (`An`).
    pub postmerge_max_angle: Option<f64>,
    /// Minimum distance for a point to be visible (`Vn`).
    pub merge_visible_distance: Option<f64>,
    /// Maximum distance below a facet for coplanar points (`Un`).
    pub merge_coplanar_distance: Option<f64>,
    /// Minimum outer-plane width (`Wn`).
    pub merge_outer_distance: Option<f64>,
    /// Turn off default pre-merging (`Q0`).
    pub disable_premerge: bool,
    /// Test vertex-neighbor convexity after post-merging (`Qv`).
    pub verify_vertex_neighbors: bool,
    /// Mark only the n largest facets good for printing (`PAn`).
    pub largest_good_facets: Option<usize>,
    /// Mark facets with area at least this value good for printing (`PFn`).
    pub minimum_good_facet_area: Option<f64>,
    /// Mark the n facets with the most merges good for printing (`PMn`).
    pub most_merged_good_facets: Option<usize>,
    /// Drop facets when normal[coordinate] <= threshold (`Pdk:n`).
    pub drop_normal_below: Vec<FacetNormalFilter>,
    /// Drop facets when normal[coordinate] >= threshold (`PDk:n`).
    pub drop_normal_above: Vec<FacetNormalFilter>,
    /// A point visible from which facets are marked good (`QGn`).
    pub good_visible_facet_point: Option<i32>,
    /// Build only facets needed to determine the good-facet output (`Qg`).
    pub only_build_good_facets: bool,
    pub trace: QhullTraceOptions,
}

/// Options for convex-hull construction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConvexHullOptions {
    /// Triangulate non-simplicial facets with Qhull's `Qt` option.
    pub triangulate: bool,
    pub qhull: QhullOptions,
}

/// Qhull input scaling applied after the Delaunay/Voronoi projection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum VoronoiScale {
    #[default]
    None,
    UnitCube,
    ScaleLastCoordinate,
}

/// Options for Delaunay triangulation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DelaunayOptions {
    /// Compute the furthest-site triangulation using `Qu`.
    pub furthest_site: bool,
    /// Use randomized outside-point processing (`Qr`) instead of furthest-point processing.
    pub random_site: bool,
    /// Add an infinity point above the lifted paraboloid (`Qz`) for cospherical inputs.
    pub cospherical: bool,
    /// Scale input coordinates for numerical stability.
    pub scale: VoronoiScale,
    pub qhull: QhullOptions,
}

/// Options for Voronoi-diagram construction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VoronoiOptions {
    /// Compute the furthest-site Voronoi diagram using `Qu`.
    pub furthest_site: bool,
    /// Use randomized outside-point processing (`Qr`) instead of furthest-point processing.
    pub random_site: bool,
    /// Add an infinity point above the lifted paraboloid (`Qz`) for cospherical inputs.
    pub cospherical: bool,
    /// Scale input coordinates for numerical stability.
    pub scale: VoronoiScale,
    /// Include bounded separating hyperplanes (`Fi`).
    pub bounded_hyperplanes: bool,
    /// Include unbounded separating hyperplanes (`Fo`).
    pub unbounded_hyperplanes: bool,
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

/// A facet hyperplane in Hessian-normal form: `normal · point + offset = 0`.
#[derive(Clone, Debug, PartialEq)]
pub struct FacetPlane {
    pub normal: Vec<f64>,
    pub offset: f64,
}

/// A separating perpendicular-bisector hyperplane for a pair of Voronoi sites.
#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiHyperplane {
    pub sites: [usize; 2],
    pub normal: Vec<f64>,
    pub offset: f64,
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
    /// Bounded separating hyperplanes (`Fi`), if requested.
    pub bounded_hyperplanes: Vec<VoronoiHyperplane>,
    /// Unbounded separating hyperplanes (`Fo`), if requested.
    pub unbounded_hyperplanes: Vec<VoronoiHyperplane>,
    /// Region index added for the Qhull infinity site (`Qz`), if present.
    pub infinity_region_index: Option<usize>,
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

    fn read_direct_hull_metadata(&self) -> Result<String, ConvexHullError> {
        let mut buffer = ptr::null_mut();
        let mut length = 0;
        let result =
            unsafe { qhull_context_read_direct_hull_metadata(self.raw, &mut buffer, &mut length) };
        if result != 0 || buffer.is_null() {
            return Err(ConvexHullError::Context(
                "could not read direct libqhull_r hull metadata".into(),
            ));
        }
        let metadata = unsafe {
            String::from_utf8_lossy(std::slice::from_raw_parts(buffer.cast::<u8>(), length))
                .into_owned()
        };
        unsafe { qhull_context_free_direct_hull_metadata(buffer) };
        Ok(metadata)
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
        validate_filter_options(&options.qhull, dimension, points.len() / dimension)?;
        let mut arguments = vec!["o", "Ft", "FC", "Fi", "Fo"];
        if options.qhull.keep_coplanar || options.qhull.keep_interior {
            arguments.push("Fc");
        }
        if options.triangulate {
            arguments.push("Qt");
        }
        let options = precision_options(&options.qhull);
        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(options);
        let command = format!("qhull {}", owned_arguments.join(" "));

        let (output, direct_metadata) = self.run_qhull_with_count_and_metadata(
            points,
            dimension,
            points.len() / dimension,
            &command,
        )?;
        let mut hull = parse_direct_hull_metadata(&direct_metadata)?;
        let output_metadata = parse_convex_hull_metadata(&output, &hull, points.len() / dimension)?;
        hull.triangulated_vertices = output_metadata.triangulated_vertices;
        hull.triangulated_facets = output_metadata.triangulated_facets;
        hull.triangulated_edge_count = output_metadata.triangulated_edge_count;
        hull.facet_centrums = output_metadata.facet_centrums;
        hull.facet_inner_planes = output_metadata.facet_inner_planes;
        hull.facet_outer_planes = output_metadata.facet_outer_planes;
        hull.facet_assigned_points = output_metadata.facet_assigned_points;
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
        validate_filter_options(&options.qhull, dimension, points.len() / dimension)?;
        if options.furthest_site && options.random_site {
            return Err(QhullComputeError::InvalidInput(
                "furthest-site and random-site modes cannot be enabled together",
            ));
        }
        let mut arguments = vec!["d"];
        if options.furthest_site {
            arguments.push("Qu");
        }
        if options.random_site {
            arguments.push("Qr");
        }
        if options.cospherical {
            arguments.push("Qz");
        }
        match options.scale {
            VoronoiScale::None => {}
            VoronoiScale::UnitCube => arguments.push("QbB"),
            VoronoiScale::ScaleLastCoordinate => arguments.push("Qbb"),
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
        validate_filter_options(&options.qhull, dimension, points.len() / dimension)?;
        if options.furthest_site && options.random_site {
            return Err(QhullComputeError::InvalidInput(
                "furthest-site and random-site modes cannot be enabled together",
            ));
        }
        let mut arguments = vec!["v"];
        if options.furthest_site {
            arguments.push("Qu");
        }
        if options.random_site {
            arguments.push("Qr");
        }
        if options.cospherical {
            arguments.push("Qz");
        }
        match options.scale {
            VoronoiScale::None => {}
            VoronoiScale::UnitCube => arguments.push("QbB"),
            VoronoiScale::ScaleLastCoordinate => arguments.push("Qbb"),
        }
        arguments.extend(["o", "Fv"]);
        if options.bounded_hyperplanes {
            arguments.push("Fi");
        }
        if options.unbounded_hyperplanes {
            arguments.push("Fo");
        }
        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(precision_options(&options.qhull));
        let command = format!("qhull {}", owned_arguments.join(" "));
        let output = self.run_qhull(points, dimension, &command)?;
        crate::format::parse_voronoi(
            &output,
            dimension,
            points.len() / dimension,
            options.bounded_hyperplanes,
            options.unbounded_hyperplanes,
        )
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

    fn run_qhull_with_count_and_metadata(
        &self,
        points: &[coordT],
        dimension: usize,
        point_count: usize,
        command_text: &str,
    ) -> Result<(String, String), QhullComputeError> {
        let (output, direct_metadata) =
            self.run_qhull_internal(points, dimension, point_count, command_text, true)?;
        let direct_metadata = direct_metadata.ok_or_else(|| {
            QhullComputeError::Context("Qhull direct hull metadata was not produced".into())
        })?;
        Ok((output, direct_metadata))
    }

    fn run_qhull_internal(
        &self,
        points: &[coordT],
        dimension: usize,
        point_count: usize,
        command_text: &str,
        read_metadata: bool,
    ) -> Result<(String, Option<String>), QhullComputeError> {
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

        let direct_metadata = if read_metadata {
            unsafe {
                (self.fns().qh_getarea)(context.raw, qhull_context_facet_list(context.raw));
            }
            Some(context.read_direct_hull_metadata()?)
        } else {
            None
        };
        Ok((context.read_output()?, direct_metadata))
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
    if options.good_facet_point.is_some()
        && (options.premerge_centrum.is_some()
            || options.postmerge_centrum.is_some()
            || options.premerge_max_angle.is_some()
            || options.postmerge_max_angle.is_some()
            || options.exact_merges)
    {
        return Err(QhullComputeError::InvalidInput(
            "QVn may not be used with facet merging",
        ));
    }
    for (name, value) in [
        ("premerge centrum", options.premerge_centrum),
        ("postmerge centrum", options.postmerge_centrum),
        ("merge outer distance", options.merge_outer_distance),
    ] {
        if value.is_some_and(|value| !value.is_finite() || value < 0.0) {
            return Err(QhullComputeError::InvalidInput(name));
        }
    }
    for value in [options.premerge_max_angle, options.postmerge_max_angle] {
        if value.is_some_and(|value| !value.is_finite() || !(-1.0..=1.0).contains(&value)) {
            return Err(QhullComputeError::InvalidInput(
                "merge maximum angles must be finite cosine values",
            ));
        }
    }
    if options
        .merge_visible_distance
        .is_some_and(|value| !value.is_finite())
        || options
            .merge_coplanar_distance
            .is_some_and(|value| !value.is_finite())
    {
        return Err(QhullComputeError::InvalidInput(
            "merge distances must be finite",
        ));
    }
    if options.trace.rerun_count.is_some_and(|value| value <= 0) {
        return Err(QhullComputeError::InvalidInput(
            "T rerun count must be greater than zero",
        ));
    }
    if options.largest_good_facets.is_some_and(|value| value == 0) {
        return Err(QhullComputeError::InvalidInput(
            "PAn facet count must be greater than zero",
        ));
    }
    if options
        .most_merged_good_facets
        .is_some_and(|value| value == 0)
    {
        return Err(QhullComputeError::InvalidInput(
            "PMn facet count must be greater than zero",
        ));
    }
    if options
        .minimum_good_facet_area
        .is_some_and(|value| !value.is_finite() || value < 0.0)
    {
        return Err(QhullComputeError::InvalidInput(
            "PFn minimum facet area must be finite and non-negative",
        ));
    }
    for filter in options
        .drop_normal_below
        .iter()
        .chain(&options.drop_normal_above)
    {
        if !filter.threshold.is_finite() {
            return Err(QhullComputeError::InvalidInput(
                "facet normal filter thresholds must be finite",
            ));
        }
    }
    Ok(())
}

fn validate_filter_options(
    options: &QhullOptions,
    dimension: usize,
    point_count: usize,
) -> Result<(), QhullComputeError> {
    for point in options
        .good_facet_point
        .into_iter()
        .chain(options.good_visible_facet_point)
    {
        let index = if point < 0 {
            point_count as i64 + point as i64
        } else {
            point as i64
        };
        if index < 0 || index >= point_count as i64 {
            return Err(QhullComputeError::InvalidInput(
                "good-facet point index is outside the input point range",
            ));
        }
    }
    for filter in options
        .drop_normal_below
        .iter()
        .chain(&options.drop_normal_above)
    {
        if filter.coordinate >= dimension {
            return Err(QhullComputeError::InvalidInput(
                "facet normal filter coordinate is outside the hull dimension",
            ));
        }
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
    if let Some(rotation) = options.random_rotation {
        arguments.push(format!("QR{rotation}"));
    }
    if options.keep_coplanar {
        arguments.push("Qc".to_string());
    }
    if options.keep_interior {
        arguments.push("Qi".to_string());
    }
    if options.only_build_good_facets || options.good_visible_facet_point.is_some() {
        arguments.push("Qg".to_string());
    }
    if let Some(point) = options.good_visible_facet_point {
        arguments.push(format!("QG{point}"));
    }
    if options.good_facet_point.is_some() {
        arguments.push("Qg".to_string());
        let point = options.good_facet_point.unwrap();
        arguments.push(format!("QV{point}"));
        arguments.push("Q0".to_string());
    }
    if let Some(count) = options.largest_good_facets {
        arguments.push(format!("PA{count}"));
    }
    if let Some(area) = options.minimum_good_facet_area {
        arguments.push(format!("PF{area}"));
    }
    if let Some(count) = options.most_merged_good_facets {
        arguments.push(format!("PM{count}"));
    }
    for filter in &options.drop_normal_below {
        arguments.push(format!("Pd{}:{}", filter.coordinate, filter.threshold));
    }
    for filter in &options.drop_normal_above {
        arguments.push(format!("PD{}:{}", filter.coordinate, filter.threshold));
    }
    if options.print_good_facets
        || options.good_facet_point.is_some()
        || options.good_visible_facet_point.is_some()
        || options.largest_good_facets.is_some()
        || options.minimum_good_facet_area.is_some()
        || options.most_merged_good_facets.is_some()
    {
        arguments.push("Pg".to_string());
    }
    if options.print_good_neighbors {
        arguments.push("PG".to_string());
    }
    if options.force_output {
        arguments.push("Po".to_string());
    }
    if options.suppress_precision_errors {
        arguments.push("Pp".to_string());
    }
    if let Some(value) = options.premerge_centrum {
        arguments.push(format!("C-{value}"));
    }
    if let Some(value) = options.postmerge_centrum {
        arguments.push(format!("C{value}"));
    }
    if let Some(value) = options.premerge_max_angle {
        arguments.push(format!("A-{value}"));
    }
    if let Some(value) = options.postmerge_max_angle {
        arguments.push(format!("A{value}"));
    }
    if let Some(value) = options.merge_visible_distance {
        arguments.push(format!("V{value}"));
    }
    if let Some(value) = options.merge_coplanar_distance {
        arguments.push(format!("U{value}"));
    }
    if let Some(value) = options.merge_outer_distance {
        arguments.push(format!("W{value}"));
    }
    if options.disable_premerge {
        arguments.push("Q0".to_string());
    }
    if options.verify_vertex_neighbors {
        arguments.push("Qv".to_string());
    }

    let trace = &options.trace;
    if let Some(level) = trace.trace_level {
        arguments.push(format!("T{level}"));
    }
    if trace.annotate_output {
        arguments.push("Ta".to_string());
    }
    if let Some(vertex) = trace.stop_after_vertex {
        arguments.push(format!("TA{vertex}"));
    }
    if let Some(point) = trace.stop_after_cone_point {
        arguments.push(format!("TC{point}"));
    }
    if trace.check_consistency {
        arguments.push("Tc".to_string());
    }
    if trace.flush_output {
        arguments.push("Tf".to_string());
    }
    if let Some(facets) = trace.progress_after_facets {
        arguments.push(format!("TF{facets}"));
    }
    if let Some(merge) = trace.nth_merge_trace {
        arguments.push(format!("TM{merge}"));
    }
    if let Some(point) = trace.trace_point {
        arguments.push(format!("TP{point}"));
    }
    if let Some(reruns) = trace.rerun_count {
        arguments.push(format!("TR{reruns}"));
    }
    if trace.collect_statistics {
        arguments.push("Ts".to_string());
    }
    if trace.verify {
        arguments.push("Tv".to_string());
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
            ..QhullOptions::default()
        };
        assert_eq!(precision_options(&options), vec!["QJ0.25", "E0.000001"]);
        assert!(validate_qhull_options(&options).is_ok());
    }

    #[test]
    fn builds_control_options() {
        let options = QhullOptions {
            random_rotation: Some(7),
            keep_coplanar: true,
            keep_interior: true,
            print_good_facets: true,
            print_good_neighbors: true,
            force_output: true,
            suppress_precision_errors: true,
            premerge_centrum: Some(1e-8),
            postmerge_centrum: Some(1e-7),
            premerge_max_angle: Some(0.99),
            postmerge_max_angle: Some(0.98),
            merge_visible_distance: Some(1e-9),
            merge_coplanar_distance: Some(1e-10),
            merge_outer_distance: Some(1e-9),
            verify_vertex_neighbors: true,
            largest_good_facets: Some(4),
            minimum_good_facet_area: Some(1e-6),
            most_merged_good_facets: Some(3),
            drop_normal_below: vec![super::FacetNormalFilter {
                coordinate: 0,
                threshold: -0.5,
            }],
            drop_normal_above: vec![super::FacetNormalFilter {
                coordinate: 2,
                threshold: 0.5,
            }],
            good_visible_facet_point: Some(-1),
            only_build_good_facets: true,
            trace: super::QhullTraceOptions {
                verify: true,
                collect_statistics: true,
                rerun_count: Some(3),
                ..super::QhullTraceOptions::default()
            },
            ..QhullOptions::default()
        };
        let arguments = precision_options(&options);
        assert!(arguments.contains(&"QR7".to_string()));
        assert!(arguments.contains(&"Qc".to_string()));
        assert!(arguments.contains(&"Qi".to_string()));
        assert!(arguments.contains(&"Pg".to_string()));
        assert!(arguments.contains(&"PG".to_string()));
        assert!(arguments.contains(&"Po".to_string()));
        assert!(arguments.contains(&"Pp".to_string()));
        assert!(arguments.contains(&"C-0.00000001".to_string()));
        assert!(arguments.contains(&"C0.0000001".to_string()));
        assert!(arguments.contains(&"A-0.99".to_string()));
        assert!(arguments.contains(&"A0.98".to_string()));
        assert!(arguments.contains(&"V0.000000001".to_string()));
        assert!(arguments.contains(&"U0.0000000001".to_string()));
        assert!(arguments.contains(&"W0.000000001".to_string()));
        assert!(arguments.contains(&"Qv".to_string()));
        assert!(arguments.contains(&"Tv".to_string()));
        assert!(arguments.contains(&"Ts".to_string()));
        assert!(arguments.contains(&"TR3".to_string()));
        assert!(arguments.contains(&"PA4".to_string()));
        assert!(arguments.contains(&"PF0.000001".to_string()));
        assert!(arguments.contains(&"PM3".to_string()));
        assert!(arguments.contains(&"Pd0:-0.5".to_string()));
        assert!(arguments.contains(&"PD2:0.5".to_string()));
        assert!(arguments.contains(&"Qg".to_string()));
        assert!(arguments.contains(&"QG-1".to_string()));
    }

    #[test]
    fn rejects_incompatible_or_invalid_precision_options() {
        assert!(
            validate_qhull_options(&QhullOptions {
                joggle: Some(0.0),
                exact_merges: true,
                max_roundoff: None,
                ..QhullOptions::default()
            })
            .is_err()
        );
        assert!(
            validate_qhull_options(&QhullOptions {
                joggle: None,
                exact_merges: false,
                max_roundoff: Some(0.0),
                ..QhullOptions::default()
            })
            .is_err()
        );
    }
}
