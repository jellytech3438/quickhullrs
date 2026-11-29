use crate::{
    ConvexHullError, QhullLibrary, QhullOptions,
    ffi::coordT,
    format::{parse_convex_hull_metadata, parse_direct_hull_metadata},
    hull::{precision_options, validate_filter_options, validate_points, validate_qhull_options},
};

/// Convex hull output. Facet indices refer to entries in `vertices`.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexHull {
    pub dimension: usize,
    pub vertices: Vec<Vec<f64>>,
    pub facets: Vec<Vec<usize>>,
    pub facet_normals: Vec<Vec<f64>>,
    pub facet_offsets: Vec<f64>,
    pub facet_neighbors: Vec<Vec<isize>>,
    pub point_facets: Vec<Vec<usize>>,
    pub surface_area: f64,
    pub volume: f64,
    pub facet_identifiers: Vec<usize>,
    pub triangulated_vertices: Vec<Vec<f64>>,
    pub triangulated_facets: Vec<Vec<usize>>,
    pub triangulated_edge_count: usize,
    pub facet_areas: Vec<f64>,
    pub facet_centrums: Vec<Vec<f64>>,
    pub facet_inner_planes: Vec<FacetPlane>,
    pub facet_outer_planes: Vec<FacetPlane>,
    pub facet_assigned_points: Vec<Vec<usize>>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConvexHullOptions {
    pub triangulate: bool,
    pub qhull: QhullOptions,
}

/// A facet hyperplane in Hessian-normal form: `normal · point + offset = 0`.
#[derive(Clone, Debug, PartialEq)]
pub struct FacetPlane {
    pub normal: Vec<f64>,
    pub offset: f64,
}

impl QhullLibrary {
    pub fn convex_hull(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<ConvexHull, ConvexHullError> {
        self.convex_hull_with_options(points, dimension, &ConvexHullOptions::default())
    }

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

        let mut owned_arguments: Vec<_> = arguments.iter().map(|arg| (*arg).to_string()).collect();
        owned_arguments.extend(precision_options(&options.qhull));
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
}
