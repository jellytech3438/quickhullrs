use crate::{
    ConvexHull, ConvexHullError, HalfspaceError, HalfspaceIntersection, VoronoiDiagram,
    VoronoiRidge, VoronoiVertex,
};

pub(crate) fn parse_off(output: &str) -> Result<ConvexHull, ConvexHullError> {
    let mut tokens = output.split_whitespace();
    if tokens.clone().next() == Some("OFF") {
        tokens.next();
    }

    let dimension = parse_count(tokens.next(), "dimension")?;
    let vertex_count = parse_count(tokens.next(), "vertex count")?;
    let facet_count = parse_count(tokens.next(), "facet count")?;
    let _edge_count = parse_count(tokens.next(), "edge count")?;

    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut vertex = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            let value = tokens
                .next()
                .ok_or_else(|| {
                    ConvexHullError::InvalidOutput("truncated vertex coordinates".into())
                })?
                .parse::<f64>()
                .map_err(|_| ConvexHullError::InvalidOutput("invalid vertex coordinate".into()))?;
            if !value.is_finite() {
                return Err(ConvexHullError::InvalidOutput(
                    "vertex coordinate is not finite".into(),
                ));
            }
            vertex.push(value);
        }
        vertices.push(vertex);
    }

    let mut facets = Vec::with_capacity(facet_count);
    for _ in 0..facet_count {
        let count = parse_count(tokens.next(), "facet vertex count")?;
        let mut facet = Vec::with_capacity(count);
        for _ in 0..count {
            let index = parse_count(tokens.next(), "facet vertex index")?;
            if index >= vertex_count {
                return Err(ConvexHullError::InvalidOutput(
                    "facet index exceeds vertex count".into(),
                ));
            }
            facet.push(index);
        }
        facets.push(facet);
    }

    let mut hull_vertex_indices: Vec<_> = facets.iter().flatten().copied().collect();
    hull_vertex_indices.sort_unstable();
    hull_vertex_indices.dedup();

    let mut remap = vec![usize::MAX; vertex_count];
    let hull_vertices = hull_vertex_indices
        .iter()
        .enumerate()
        .map(|(new_index, &old_index)| {
            remap[old_index] = new_index;
            vertices[old_index].clone()
        })
        .collect();
    for facet in &mut facets {
        for index in facet {
            *index = remap[*index];
        }
    }

    Ok(ConvexHull {
        dimension,
        vertices: hull_vertices,
        facets,
    })
}

fn parse_count(token: Option<&str>, name: &str) -> Result<usize, ConvexHullError> {
    token
        .ok_or_else(|| ConvexHullError::InvalidOutput(format!("missing {name} in OFF output")))?
        .parse::<usize>()
        .map_err(|_| ConvexHullError::InvalidOutput(format!("invalid {name} in OFF output")))
}

pub(crate) fn parse_halfspace_intersection(
    output: &str,
    dimension: usize,
) -> Result<HalfspaceIntersection, HalfspaceError> {
    let mut tokens = output.split_whitespace();
    let output_dimension = parse_count(tokens.next(), "intersection dimension")?;
    if output_dimension != dimension {
        return Err(HalfspaceError::InvalidOutput(
            "intersection dimension does not match input".into(),
        ));
    }

    let vertex_count = parse_count(tokens.next(), "intersection vertex count")?;
    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut vertex = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            let coordinate = tokens
                .next()
                .ok_or_else(|| {
                    HalfspaceError::InvalidOutput("truncated intersection coordinates".into())
                })?
                .parse::<f64>()
                .map_err(|_| {
                    HalfspaceError::InvalidOutput("invalid intersection coordinate".into())
                })?;
            if !coordinate.is_finite() {
                return Err(HalfspaceError::InvalidOutput(
                    "intersection coordinate is not finite".into(),
                ));
            }
            vertex.push(coordinate);
        }
        vertices.push(vertex);
    }
    if tokens.next().is_some() {
        return Err(HalfspaceError::InvalidOutput(
            "unexpected trailing data in halfspace output".into(),
        ));
    }

    Ok(HalfspaceIntersection {
        dimension,
        vertices,
    })
}

pub(crate) fn parse_delaunay(
    output: &str,
    dimension: usize,
    point_count: usize,
) -> Result<Vec<Vec<usize>>, ConvexHullError> {
    let mut tokens = output.split_whitespace();
    let simplex_count = parse_count(tokens.next(), "simplex count")?;
    let simplex_size = dimension
        .checked_add(1)
        .ok_or_else(|| ConvexHullError::InvalidOutput("simplex dimension overflow".into()))?;

    let mut simplices = Vec::with_capacity(simplex_count);
    for _ in 0..simplex_count {
        let mut simplex = Vec::with_capacity(simplex_size);
        for _ in 0..simplex_size {
            let index = parse_count(tokens.next(), "Delaunay point index")?;
            if index >= point_count {
                return Err(ConvexHullError::InvalidOutput(
                    "Delaunay point index exceeds input point count".into(),
                ));
            }
            simplex.push(index);
        }
        simplices.push(simplex);
    }

    if tokens.next().is_some() {
        return Err(ConvexHullError::InvalidOutput(
            "unexpected trailing data in Delaunay output".into(),
        ));
    }
    Ok(simplices)
}

pub(crate) fn parse_voronoi(
    output: &str,
    dimension: usize,
    site_count: usize,
) -> Result<VoronoiDiagram, ConvexHullError> {
    const QH_INFINITE: f64 = -10.101;

    let mut tokens = output.split_whitespace();
    let output_dimension = parse_count(tokens.next(), "Voronoi dimension")?;
    if output_dimension != dimension {
        return Err(ConvexHullError::InvalidOutput(
            "Voronoi output dimension does not match input".into(),
        ));
    }

    let vertex_count = parse_count(tokens.next(), "Voronoi vertex count")?;
    let region_count = parse_count(tokens.next(), "Voronoi region count")?;
    let _edge_count = parse_count(tokens.next(), "Voronoi edge count")?;
    if region_count != site_count {
        return Err(ConvexHullError::InvalidOutput(
            "Voronoi region count does not match input site count".into(),
        ));
    }

    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut coordinates = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            let coordinate = tokens
                .next()
                .ok_or_else(|| {
                    ConvexHullError::InvalidOutput("truncated Voronoi coordinates".into())
                })?
                .parse::<f64>()
                .map_err(|_| ConvexHullError::InvalidOutput("invalid Voronoi coordinate".into()))?;
            if !coordinate.is_finite() {
                return Err(ConvexHullError::InvalidOutput(
                    "Voronoi coordinate is not finite".into(),
                ));
            }
            coordinates.push(coordinate);
        }
        if coordinates
            .iter()
            .all(|coordinate| *coordinate == QH_INFINITE)
        {
            vertices.push(VoronoiVertex::Infinity);
        } else {
            vertices.push(VoronoiVertex::Finite(coordinates));
        }
    }
    if !matches!(vertices.first(), Some(VoronoiVertex::Infinity)) {
        return Err(ConvexHullError::InvalidOutput(
            "Qhull output is missing its infinity vertex".into(),
        ));
    }

    let mut regions = Vec::with_capacity(region_count);
    for _ in 0..region_count {
        let count = parse_count(tokens.next(), "Voronoi region vertex count")?;
        let mut region = Vec::with_capacity(count);
        for _ in 0..count {
            let index = parse_count(tokens.next(), "Voronoi region vertex index")?;
            if index >= vertex_count {
                return Err(ConvexHullError::InvalidOutput(
                    "Voronoi region index exceeds vertex count".into(),
                ));
            }
            region.push(index);
        }
        regions.push(region);
    }

    let ridge_count = parse_count(tokens.next(), "Voronoi ridge count")?;
    let mut ridges = Vec::with_capacity(ridge_count);
    for _ in 0..ridge_count {
        let count = parse_count(tokens.next(), "Voronoi ridge index count")?;
        if count < 2 {
            return Err(ConvexHullError::InvalidOutput(
                "Voronoi ridge contains fewer than two site indices".into(),
            ));
        }
        let first_site = parse_count(tokens.next(), "Voronoi ridge site index")?;
        let second_site = parse_count(tokens.next(), "Voronoi ridge site index")?;
        if first_site >= site_count || second_site >= site_count || first_site == second_site {
            return Err(ConvexHullError::InvalidOutput(
                "Voronoi ridge has invalid adjacent-site indices".into(),
            ));
        }

        let ridge_vertex_count = count - 2;
        let mut ridge_vertices = Vec::with_capacity(ridge_vertex_count);
        for _ in 0..ridge_vertex_count {
            let index = parse_count(tokens.next(), "Voronoi ridge vertex index")?;
            if index >= vertex_count {
                return Err(ConvexHullError::InvalidOutput(
                    "Voronoi ridge index exceeds vertex count".into(),
                ));
            }
            ridge_vertices.push(index);
        }
        ridges.push(VoronoiRidge {
            sites: [first_site, second_site],
            vertices: ridge_vertices,
        });
    }

    if tokens.next().is_some() {
        return Err(ConvexHullError::InvalidOutput(
            "unexpected trailing data in Voronoi output".into(),
        ));
    }

    Ok(VoronoiDiagram {
        dimension,
        vertices,
        regions,
        ridges,
    })
}

#[cfg(test)]
mod tests {
    use super::{parse_delaunay, parse_halfspace_intersection, parse_off, parse_voronoi};
    use crate::VoronoiVertex;

    #[test]
    fn parses_off_and_discards_interior_points() {
        let hull = parse_off("2\n5 4 4\n-1 -1\n1 -1\n1 1\n-1 1\n0 0\n2 0 1\n2 1 2\n2 3 0\n2 2 3\n")
            .unwrap();

        assert_eq!(hull.dimension, 2);
        assert_eq!(hull.vertices.len(), 4);
        assert_eq!(hull.facets.len(), 4);
        assert!(hull.facets.iter().all(|facet| facet.len() == 2));
        assert!(hull.facets.iter().flatten().all(|&index| index < 4));
    }

    #[test]
    fn parses_delaunay_simplices() {
        let simplices = parse_delaunay("4\n1 4 0\n2 4 1\n4 3 0\n3 4 2\n", 2, 5).unwrap();
        assert_eq!(
            simplices,
            vec![vec![1, 4, 0], vec![2, 4, 1], vec![4, 3, 0], vec![3, 4, 2]]
        );
    }

    #[test]
    fn parses_halfspace_intersection_vertices() {
        let result = parse_halfspace_intersection("2\n4\n-1 -1\n1 -1\n1 1\n-1 1\n", 2).unwrap();
        assert_eq!(result.dimension, 2);
        assert_eq!(result.vertices.len(), 4);
        assert!(result.vertices.iter().all(|vertex| vertex.len() == 2));
    }

    #[test]
    fn parses_voronoi_regions_and_ridges() {
        let output = "2\n5 5 1\n\
            -10.101 -10.101\n0 -1\n1 0\n-1 0\n0 1\n\
            3 3 0 1\n3 2 0 1\n3 4 0 2\n3 4 0 3\n4 4 2 1 3\n\
            8\n\
            4 0 3 0 3\n4 0 1 0 1\n4 0 4 1 3\n4 1 2 0 2\n\
            4 1 4 1 2\n4 2 3 0 4\n4 2 4 2 4\n4 3 4 3 4\n";
        let diagram = parse_voronoi(output, 2, 5).unwrap();

        assert_eq!(diagram.vertices.len(), 5);
        assert_eq!(diagram.regions.len(), 5);
        assert_eq!(diagram.ridges.len(), 8);
        assert_eq!(diagram.vertices[0], VoronoiVertex::Infinity);
        assert!(diagram.regions.iter().any(|region| region.contains(&0)));
        assert!(
            diagram
                .ridges
                .iter()
                .all(|ridge| ridge.vertices.len() == 2 && ridge.sites[0] != ridge.sites[1])
        );
    }
}
