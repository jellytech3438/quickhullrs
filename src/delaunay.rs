use crate::{
    DelaunayError, QhullComputeError, QhullLibrary, QhullOptions, VoronoiScale,
    ffi::coordT,
    hull::{precision_options, validate_filter_options, validate_points, validate_qhull_options},
};

/// Options for Delaunay triangulation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DelaunayOptions {
    pub furthest_site: bool,
    pub random_site: bool,
    pub cospherical: bool,
    pub scale: VoronoiScale,
    pub qhull: QhullOptions,
}

/// Delaunay simplices, expressed as indices into the original input points.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DelaunayTriangulation {
    pub dimension: usize,
    pub simplices: Vec<Vec<usize>>,
}

impl QhullLibrary {
    pub fn delaunay(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<DelaunayTriangulation, DelaunayError> {
        self.delaunay_with_options(points, dimension, &DelaunayOptions::default())
    }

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
}
