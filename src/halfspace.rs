use crate::{
    HalfspaceError, QhullLibrary, QhullOptions,
    ffi::coordT,
    format::parse_halfspace_intersection,
    hull::{precision_options, validate_qhull_options},
};

#[derive(Clone, Debug, PartialEq)]
pub struct HalfspaceIntersection {
    pub dimension: usize,
    pub vertices: Vec<Vec<f64>>,
}

impl QhullLibrary {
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

    pub fn halfspace_intersection_with_options(
        &self,
        halfspaces: &[coordT],
        dimension: usize,
        feasible_point: &[coordT],
        options: &QhullOptions,
    ) -> Result<HalfspaceIntersection, HalfspaceError> {
        if dimension < 2 {
            return Err(crate::QhullComputeError::InvalidInput(
                "dimension must be at least 2",
            ));
        }
        validate_qhull_options(options)?;
        if feasible_point.len() != dimension {
            return Err(crate::QhullComputeError::InvalidInput(
                "feasible point coordinate count must equal dimension",
            ));
        }

        let row_width = dimension
            .checked_add(1)
            .ok_or(crate::QhullComputeError::InvalidInput(
                "dimension is too large",
            ))?;
        if halfspaces.len() % row_width != 0 {
            return Err(crate::QhullComputeError::InvalidInput(
                "halfspace coordinate count must be divisible by dimension + 1",
            ));
        }

        let halfspace_count = halfspaces.len() / row_width;
        if halfspace_count <= dimension {
            return Err(crate::QhullComputeError::InvalidInput(
                "provide at least dimension + 1 halfspaces",
            ));
        }
        if halfspaces
            .iter()
            .chain(feasible_point)
            .any(|coordinate| !coordinate.is_finite())
        {
            return Err(crate::QhullComputeError::InvalidInput(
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
}
