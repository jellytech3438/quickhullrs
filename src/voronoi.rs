use crate::{
    QhullComputeError, QhullLibrary, QhullOptions, VoronoiError,
    ffi::coordT,
    hull::{precision_options, validate_filter_options, validate_points, validate_qhull_options},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum VoronoiScale {
    #[default]
    None,
    UnitCube,
    ScaleLastCoordinate,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct VoronoiOptions {
    pub furthest_site: bool,
    pub random_site: bool,
    pub cospherical: bool,
    pub scale: VoronoiScale,
    pub bounded_hyperplanes: bool,
    pub unbounded_hyperplanes: bool,
    pub qhull: QhullOptions,
}

#[derive(Clone, Debug, PartialEq)]
pub enum VoronoiVertex {
    Infinity,
    Finite(Vec<f64>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiHyperplane {
    pub sites: [usize; 2],
    pub normal: Vec<f64>,
    pub offset: f64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VoronoiRidge {
    pub sites: [usize; 2],
    pub vertices: Vec<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiDiagram {
    pub dimension: usize,
    pub vertices: Vec<VoronoiVertex>,
    pub regions: Vec<Vec<usize>>,
    pub ridges: Vec<VoronoiRidge>,
    pub bounded_hyperplanes: Vec<VoronoiHyperplane>,
    pub unbounded_hyperplanes: Vec<VoronoiHyperplane>,
    pub infinity_region_index: Option<usize>,
}

impl QhullLibrary {
    pub fn voronoi(
        &self,
        points: &[coordT],
        dimension: usize,
    ) -> Result<VoronoiDiagram, VoronoiError> {
        self.voronoi_with_options(points, dimension, &VoronoiOptions::default())
    }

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
}
