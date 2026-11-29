use crate::{
    ConvexHull, ConvexHullError, HalfspaceError, HalfspaceIntersection, VoronoiDiagram,
    VoronoiHyperplane, VoronoiRidge, VoronoiVertex,
};

#[cfg(test)]
pub(crate) fn parse_off(output: &str) -> Result<ConvexHull, ConvexHullError> {
    let (hull, consumed) = parse_off_prefix(output)?;
    if output.split_whitespace().count() != consumed {
        return Err(ConvexHullError::InvalidOutput(
            "unexpected trailing data in OFF output".into(),
        ));
    }
    Ok(hull)
}

pub(crate) struct ConvexHullMetadata {
    pub facet_normals: Vec<Vec<f64>>,
    pub facet_offsets: Vec<f64>,
    pub facet_neighbors: Vec<Vec<isize>>,
    pub point_facets: Vec<Vec<usize>>,
    pub facet_identifiers: Vec<usize>,
    pub triangulated_vertices: Vec<Vec<f64>>,
    pub triangulated_facets: Vec<Vec<usize>>,
    pub triangulated_edge_count: usize,
    pub facet_areas: Vec<f64>,
    pub facet_centrums: Vec<Vec<f64>>,
    pub facet_inner_planes: Vec<crate::FacetPlane>,
    pub facet_outer_planes: Vec<crate::FacetPlane>,
    pub facet_assigned_points: Vec<Vec<usize>>,
}

pub(crate) fn parse_convex_hull_metadata(
    output: &str,
    hull: &ConvexHull,
    input_point_count: usize,
) -> Result<ConvexHullMetadata, ConvexHullError> {
    let data = hull_output_data(output);
    let tokens: Vec<_> = data.split_whitespace().collect();
    let (_, mut cursor) = parse_off_prefix(output)?;
    let normal_dimension = parse_count(tokens.get(cursor).copied(), "normal dimension")?;
    cursor += 1;
    if normal_dimension != hull.dimension + 1 {
        return Err(ConvexHullError::InvalidOutput(
            "normal output dimension does not equal hull dimension + 1".into(),
        ));
    }
    let normal_count = parse_count(tokens.get(cursor).copied(), "normal count")?;
    cursor += 1;
    if normal_count != hull.facets.len() {
        return Err(ConvexHullError::InvalidOutput(
            "normal count does not match hull facet count".into(),
        ));
    }

    let mut facet_normals = Vec::with_capacity(normal_count);
    let mut facet_offsets = Vec::with_capacity(normal_count);
    for _ in 0..normal_count {
        let mut normal = Vec::with_capacity(hull.dimension);
        for _ in 0..hull.dimension {
            normal.push(parse_finite(
                tokens.get(cursor).copied(),
                "facet normal coordinate",
            )?);
            cursor += 1;
        }
        facet_offsets.push(parse_finite(
            tokens.get(cursor).copied(),
            "facet normal offset",
        )?);
        cursor += 1;
        facet_normals.push(normal);
    }

    let neighbor_facet_count = parse_count(tokens.get(cursor).copied(), "neighbor facet count")?;
    cursor += 1;
    if neighbor_facet_count != hull.facets.len() {
        return Err(ConvexHullError::InvalidOutput(
            "neighbor facet count does not match hull facet count".into(),
        ));
    }
    let mut facet_neighbors = Vec::with_capacity(neighbor_facet_count);
    for facet_index in 0..neighbor_facet_count {
        let count = parse_count(tokens.get(cursor).copied(), "facet neighbor count")?;
        cursor += 1;
        let mut neighbors = Vec::with_capacity(count);
        for _ in 0..count {
            let neighbor = parse_signed_count(tokens.get(cursor).copied(), "facet neighbor index")?;
            cursor += 1;
            if !neighbor.is_negative()
                && (neighbor as usize >= hull.facets.len() || neighbor as usize == facet_index)
            {
                return Err(ConvexHullError::InvalidOutput(
                    "facet neighbor index is invalid".into(),
                ));
            }
            neighbors.push(neighbor);
        }
        facet_neighbors.push(neighbors);
    }

    let point_count = parse_count(tokens.get(cursor).copied(), "point incidence count")?;
    cursor += 1;
    if point_count != input_point_count {
        return Err(ConvexHullError::InvalidOutput(
            "point incidence count does not match input point count".into(),
        ));
    }
    let mut point_facets = Vec::with_capacity(point_count);
    for _ in 0..point_count {
        let count = parse_count(tokens.get(cursor).copied(), "incident facet count")?;
        cursor += 1;
        let mut facets = Vec::with_capacity(count);
        for _ in 0..count {
            let facet = parse_count(tokens.get(cursor).copied(), "incident facet index")?;
            cursor += 1;
            if facet >= hull.facets.len() {
                return Err(ConvexHullError::InvalidOutput(
                    "point incidence facet index is invalid".into(),
                ));
            }
            facets.push(facet);
        }
        point_facets.push(facets);
    }

    let identifier_count = parse_count(tokens.get(cursor).copied(), "facet identifier count")?;
    cursor += 1;
    if identifier_count != hull.facets.len() {
        return Err(ConvexHullError::InvalidOutput(
            "facet identifier count does not match hull facet count".into(),
        ));
    }
    let mut facet_identifiers = Vec::with_capacity(identifier_count);
    for _ in 0..identifier_count {
        facet_identifiers.push(parse_count(
            tokens.get(cursor).copied(),
            "facet identifier",
        )?);
        cursor += 1;
    }

    let triangulated_dimension =
        parse_count(tokens.get(cursor).copied(), "triangulated dimension")?;
    cursor += 1;
    if triangulated_dimension != hull.dimension {
        return Err(ConvexHullError::InvalidOutput(
            "triangulated dimension does not match hull dimension".into(),
        ));
    }
    let triangulated_vertex_count =
        parse_count(tokens.get(cursor).copied(), "triangulated vertex count")?;
    cursor += 1;
    let triangulated_facet_count =
        parse_count(tokens.get(cursor).copied(), "triangulated facet count")?;
    cursor += 1;
    let triangulated_edge_count =
        parse_count(tokens.get(cursor).copied(), "triangulated edge count")?;
    cursor += 1;

    let mut triangulated_vertices = Vec::with_capacity(triangulated_vertex_count);
    for _ in 0..triangulated_vertex_count {
        let mut vertex = Vec::with_capacity(triangulated_dimension);
        for _ in 0..triangulated_dimension {
            vertex.push(parse_finite(
                tokens.get(cursor).copied(),
                "triangulated vertex coordinate",
            )?);
            cursor += 1;
        }
        triangulated_vertices.push(vertex);
    }

    let mut triangulated_facets = Vec::with_capacity(triangulated_facet_count);
    for _ in 0..triangulated_facet_count {
        let count = parse_count(tokens.get(cursor).copied(), "triangulated facet size")?;
        cursor += 1;
        let mut facet = Vec::with_capacity(count);
        for _ in 0..count {
            let index = parse_count(tokens.get(cursor).copied(), "triangulated facet index")?;
            cursor += 1;
            if index >= triangulated_vertex_count {
                return Err(ConvexHullError::InvalidOutput(
                    "triangulated facet index exceeds triangulated vertex count".into(),
                ));
            }
            facet.push(index);
        }
        triangulated_facets.push(facet);
    }

    let facet_area_count = parse_count(tokens.get(cursor).copied(), "facet area count")?;
    cursor += 1;
    if facet_area_count != hull.facets.len() {
        return Err(ConvexHullError::InvalidOutput(
            "facet area count does not match hull facet count".into(),
        ));
    }
    let mut facet_areas = Vec::with_capacity(facet_area_count);
    for _ in 0..facet_area_count {
        let area = parse_finite(tokens.get(cursor).copied(), "facet area")?;
        cursor += 1;
        if area < 0.0 {
            return Err(ConvexHullError::InvalidOutput(
                "facet area must not be negative".into(),
            ));
        }
        facet_areas.push(area);
    }

    let centrum_dimension = parse_count(tokens.get(cursor).copied(), "facet centrum dimension")?;
    cursor += 1;
    if centrum_dimension != hull.dimension {
        return Err(ConvexHullError::InvalidOutput(
            "facet centrum dimension does not match hull dimension".into(),
        ));
    }
    let centrum_count = parse_count(tokens.get(cursor).copied(), "facet centrum count")?;
    cursor += 1;
    if centrum_count != hull.facets.len() {
        return Err(ConvexHullError::InvalidOutput(
            "facet centrum count does not match hull facet count".into(),
        ));
    }
    let mut facet_centrums = Vec::with_capacity(centrum_count);
    for _ in 0..centrum_count {
        let mut centrum = Vec::with_capacity(centrum_dimension);
        for _ in 0..centrum_dimension {
            centrum.push(parse_finite(
                tokens.get(cursor).copied(),
                "facet centrum coordinate",
            )?);
            cursor += 1;
        }
        facet_centrums.push(centrum);
    }

    let facet_inner_planes = parse_plane_section(
        &tokens,
        &mut cursor,
        hull.dimension,
        hull.facets.len(),
        "inner",
    )?;
    let facet_outer_planes = parse_plane_section(
        &tokens,
        &mut cursor,
        hull.dimension,
        hull.facets.len(),
        "outer",
    )?;

    let mut facet_assigned_points = vec![Vec::new(); hull.facets.len()];
    if cursor < tokens.len() {
        let assigned_facet_count =
            parse_count(tokens.get(cursor).copied(), "assigned-point facet count")?;
        cursor += 1;
        if assigned_facet_count != hull.facets.len() {
            return Err(ConvexHullError::InvalidOutput(
                "assigned-point facet count does not match hull facet count".into(),
            ));
        }
        for (facet_index, assigned) in facet_assigned_points.iter_mut().enumerate() {
            let count = parse_count(tokens.get(cursor).copied(), "assigned-point count")?;
            cursor += 1;
            for _ in 0..count {
                let point = parse_count(tokens.get(cursor).copied(), "assigned point index")?;
                cursor += 1;
                if point >= input_point_count {
                    return Err(ConvexHullError::InvalidOutput(format!(
                        "assigned point index is invalid for facet {facet_index}"
                    )));
                }
                assigned.push(point);
            }
        }
    }

    if cursor != tokens.len() {
        return Err(ConvexHullError::InvalidOutput(
            "unexpected trailing data after facet geometry output".into(),
        ));
    }

    Ok(ConvexHullMetadata {
        facet_normals,
        facet_offsets,
        facet_neighbors,
        point_facets,
        facet_identifiers,
        triangulated_vertices,
        triangulated_facets,
        triangulated_edge_count,
        facet_areas,
        facet_centrums,
        facet_inner_planes,
        facet_outer_planes,
        facet_assigned_points,
    })
}

pub(crate) fn parse_off_prefix(output: &str) -> Result<(ConvexHull, usize), ConvexHullError> {
    let data = hull_output_data(output);
    let tokens: Vec<_> = data.split_whitespace().collect();
    let mut cursor = 0;
    if tokens.first() == Some(&"OFF") {
        cursor += 1;
    }
    let dimension = parse_count(tokens.get(cursor).copied(), "dimension")?;
    cursor += 1;
    let vertex_count = parse_count(tokens.get(cursor).copied(), "vertex count")?;
    cursor += 1;
    let facet_count = parse_count(tokens.get(cursor).copied(), "facet count")?;
    cursor += 1;
    let _edge_count = parse_count(tokens.get(cursor).copied(), "edge count")?;
    cursor += 1;

    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut vertex = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            vertex.push(parse_finite(
                tokens.get(cursor).copied(),
                "vertex coordinate",
            )?);
            cursor += 1;
        }
        vertices.push(vertex);
    }

    let mut facets = Vec::with_capacity(facet_count);
    for _ in 0..facet_count {
        let count = parse_count(tokens.get(cursor).copied(), "facet vertex count")?;
        cursor += 1;
        let mut facet = Vec::with_capacity(count);
        for _ in 0..count {
            let index = parse_count(tokens.get(cursor).copied(), "facet vertex index")?;
            cursor += 1;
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

    Ok((
        ConvexHull {
            dimension,
            vertices: hull_vertices,
            facets,
            facet_normals: Vec::new(),
            facet_offsets: Vec::new(),
            facet_neighbors: Vec::new(),
            point_facets: Vec::new(),
            surface_area: 0.0,
            volume: 0.0,
            facet_identifiers: Vec::new(),
            triangulated_vertices: Vec::new(),
            triangulated_facets: Vec::new(),
            triangulated_edge_count: 0,
            facet_areas: Vec::new(),
            facet_centrums: Vec::new(),
            facet_inner_planes: Vec::new(),
            facet_outer_planes: Vec::new(),
            facet_assigned_points: Vec::new(),
        },
        cursor,
    ))
}

fn hull_output_data(output: &str) -> String {
    if output.trim_start().starts_with("Convex hull of ") {
        let mut lines = output.lines();
        lines.next();
        lines
            .skip_while(|line| !line.trim().is_empty())
            .skip_while(|line| line.trim().is_empty())
            .collect::<Vec<_>>()
            .join("\n")
    } else {
        output.to_string()
    }
}

fn parse_plane_section(
    tokens: &[&str],
    cursor: &mut usize,
    dimension: usize,
    facet_count: usize,
    plane_name: &str,
) -> Result<Vec<crate::FacetPlane>, ConvexHullError> {
    let plane_dimension = parse_count(
        tokens.get(*cursor).copied(),
        &format!("{plane_name} plane dimension"),
    )?;
    *cursor += 1;
    if plane_dimension != dimension + 1 {
        return Err(ConvexHullError::InvalidOutput(format!(
            "{plane_name} plane dimension does not equal hull dimension + 1"
        )));
    }
    let plane_count = parse_count(
        tokens.get(*cursor).copied(),
        &format!("{plane_name} plane count"),
    )?;
    *cursor += 1;
    if plane_count != facet_count {
        return Err(ConvexHullError::InvalidOutput(format!(
            "{plane_name} plane count does not match hull facet count"
        )));
    }

    let mut planes = Vec::with_capacity(plane_count);
    for _ in 0..plane_count {
        let mut normal = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            normal.push(parse_finite(
                tokens.get(*cursor).copied(),
                &format!("{plane_name} plane normal coordinate"),
            )?);
            *cursor += 1;
        }
        let offset = parse_finite(
            tokens.get(*cursor).copied(),
            &format!("{plane_name} plane offset"),
        )?;
        *cursor += 1;
        planes.push(crate::FacetPlane { normal, offset });
    }
    Ok(planes)
}

fn parse_finite(token: Option<&str>, name: &str) -> Result<f64, ConvexHullError> {
    let value = token
        .ok_or_else(|| ConvexHullError::InvalidOutput(format!("missing {name}")))?
        .parse::<f64>()
        .map_err(|_| ConvexHullError::InvalidOutput(format!("invalid {name}")))?;
    if !value.is_finite() {
        return Err(ConvexHullError::InvalidOutput(format!(
            "{name} is not finite"
        )));
    }
    Ok(value)
}

fn parse_signed_count(token: Option<&str>, name: &str) -> Result<isize, ConvexHullError> {
    token
        .ok_or_else(|| ConvexHullError::InvalidOutput(format!("missing {name}")))?
        .parse::<isize>()
        .map_err(|_| ConvexHullError::InvalidOutput(format!("invalid {name}")))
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

fn parse_voronoi_hyperplanes<'a>(
    tokens: &mut impl Iterator<Item = &'a str>,
    dimension: usize,
    site_count: usize,
    name: &str,
) -> Result<Vec<VoronoiHyperplane>, ConvexHullError> {
    let count = parse_count(tokens.next(), &format!("{name} Voronoi hyperplane count"))?;
    let expected_line_size = dimension
        .checked_add(3)
        .ok_or_else(|| ConvexHullError::InvalidOutput("hyperplane dimension overflow".into()))?;
    let mut hyperplanes = Vec::with_capacity(count);
    for _ in 0..count {
        let line_size = parse_count(tokens.next(), &format!("{name} hyperplane line size"))?;
        if line_size != expected_line_size {
            return Err(ConvexHullError::InvalidOutput(format!(
                "unexpected size in {name} Voronoi hyperplane"
            )));
        }
        let first_site = parse_count(tokens.next(), &format!("{name} hyperplane site index"))?;
        let second_site = parse_count(tokens.next(), &format!("{name} hyperplane site index"))?;
        if first_site >= site_count || second_site >= site_count || first_site == second_site {
            return Err(ConvexHullError::InvalidOutput(
                "Voronoi hyperplane has invalid adjacent-site indices".into(),
            ));
        }
        let mut normal = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            let coordinate = parse_finite(
                tokens.next(),
                &format!("{name} hyperplane normal coordinate"),
            )?;
            normal.push(coordinate);
        }
        let offset = parse_finite(tokens.next(), &format!("{name} hyperplane offset"))?;
        hyperplanes.push(VoronoiHyperplane {
            sites: [first_site, second_site],
            normal,
            offset,
        });
    }
    Ok(hyperplanes)
}

pub(crate) fn parse_voronoi(
    output: &str,
    dimension: usize,
    site_count: usize,
    parse_bounded_hyperplanes: bool,
    parse_unbounded_hyperplanes: bool,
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
    if region_count != site_count && region_count != site_count + 1 {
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

    let bounded_hyperplanes = if parse_bounded_hyperplanes {
        parse_voronoi_hyperplanes(&mut tokens, dimension, site_count, "bounded")?
    } else {
        Vec::new()
    };
    let unbounded_hyperplanes = if parse_unbounded_hyperplanes {
        parse_voronoi_hyperplanes(&mut tokens, dimension, site_count, "unbounded")?
    } else {
        Vec::new()
    };

    if tokens.next().is_some() {
        return Err(ConvexHullError::InvalidOutput(
            "unexpected trailing data in Voronoi output".into(),
        ));
    }

    let infinity_region_index = (region_count == site_count + 1).then(|| region_count - 1);
    Ok(VoronoiDiagram {
        dimension,
        vertices,
        regions,
        ridges,
        bounded_hyperplanes,
        unbounded_hyperplanes,
        infinity_region_index,
    })
}

#[cfg(test)]
mod tests {
    use super::{
        parse_convex_hull_metadata, parse_delaunay, parse_halfspace_intersection, parse_off,
        parse_off_prefix, parse_voronoi,
    };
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
    fn parses_hull_metadata_and_summary_after_off_output() {
        let output = concat!(
            "Convex hull of 6 points in 2-d:\n\n",
            "2\n6 4 4\n-1 -1\n2 -1\n2 2\n-1 2\n0.1 0.2\n0.4 1\n",
            "2 0 1\n2 1 2\n2 3 0\n2 2 3\n",
            "3\n4\n-0 -1 -1\n1 -0 -2\n-1 0 -1\n-0 1 -2\n",
            "4\n2 2 1\n2 0 3\n2 0 3\n2 1 2\n",
            "6\n2 0 2\n2 1 0\n2 3 1\n2 2 3\n0\n0\n",
            "4\n1\n2\n6\n8\n",
            "2\n6 4 4\n-1 -1\n2 -1\n2 2\n-1 2\n0.1 0.2\n0.4 1\n",
            "2 0 1\n2 1 2\n2 3 0\n2 2 3\n",
            "4\n2\n2\n2\n2\n",
            "2\n4\n-1 0\n0 -1\n1 0\n0 1\n",
            "3\n4\n-1 0 -1\n0 -1 -1\n1 0 -1\n0 1 -1\n",
            "3\n4\n-1 0 -1.1\n0 -1 -1.1\n1 0 -1.1\n0 1 -1.1\n",
        );
        let (hull, _) = parse_off_prefix(output).unwrap();
        let metadata = parse_convex_hull_metadata(output, &hull, 6).unwrap();

        assert_eq!(hull.vertices.len(), 4);
        assert_eq!(metadata.facet_normals.len(), 4);
        assert_eq!(metadata.facet_offsets.len(), 4);
        assert_eq!(metadata.facet_neighbors.len(), 4);
        assert_eq!(metadata.point_facets.len(), 6);
        assert_eq!(metadata.point_facets[4], Vec::<usize>::new());
        assert_eq!(metadata.facet_identifiers, vec![1, 2, 6, 8]);
        assert_eq!(metadata.triangulated_vertices.len(), 6);
        assert_eq!(metadata.triangulated_facets.len(), 4);
        assert_eq!(metadata.triangulated_edge_count, 4);
        assert_eq!(metadata.facet_areas, vec![2.0, 2.0, 2.0, 2.0]);
        assert_eq!(metadata.facet_centrums.len(), 4);
        assert_eq!(metadata.facet_inner_planes.len(), 4);
        assert_eq!(metadata.facet_outer_planes.len(), 4);
    }

    #[test]
    fn parses_voronoi_separating_hyperplanes() {
        let output = "2\n5 5 1\n\
            -10.101 -10.101\n0 -1\n1 0\n-1 0\n0 1\n\
            3 3 0 1\n3 2 0 1\n3 4 0 2\n3 4 0 3\n4 4 2 1 3\n\
            8\n4 0 3 0 3\n4 0 4 1 3\n4 0 1 0 1\n4 1 4 1 2\n\
            4 1 2 0 2\n4 2 3 0 4\n4 2 4 2 4\n4 3 4 3 4\n\
            4\n5 0 4 0.7071067811865475 0.7071067811865475 0.7071067811865475\n\
            5 1 4 -0.7071067811865475 0.7071067811865475 0.7071067811865475\n\
            5 2 4 -0.7071067811865475 -0.7071067811865475 0.7071067811865475\n\
            5 3 4 0.7071067811865475 -0.7071067811865475 0.7071067811865475\n\
            4\n5 0 3 -1 0 -1\n5 0 1 1 0 0\n5 1 2 -1 0 1\n5 2 3 -1 0 0\n";
        let diagram = parse_voronoi(output, 2, 5, true, true).unwrap();
        assert_eq!(diagram.bounded_hyperplanes.len(), 4);
        assert_eq!(diagram.unbounded_hyperplanes.len(), 4);
        assert_eq!(diagram.bounded_hyperplanes[0].sites, [0, 4]);
        assert_eq!(diagram.bounded_hyperplanes[0].normal.len(), 2);
        assert!(diagram.bounded_hyperplanes[0].offset.is_finite());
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
        let diagram = parse_voronoi(output, 2, 5, false, false).unwrap();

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
