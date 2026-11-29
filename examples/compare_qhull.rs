use quickhull::{QhullLibrary, VoronoiDiagram, VoronoiVertex};
use std::{
    error::Error,
    io::{self, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const TOLERANCE: f64 = 1e-8;

fn main() -> Result<(), Box<dyn Error>> {
    let bin_dir = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("qhull-install").join("bin"));
    let library_path = bin_dir.join(qhull_library_name());
    let library = unsafe { QhullLibrary::from_path(&library_path)? };

    let planar_points = [
        -1.0, -1.0, //
        2.0, -1.0, //
        2.0, 2.0, //
        -1.0, 2.0, //
        0.1, 0.2, //
        0.4, 1.0,
    ];
    compare_geometry_case(&bin_dir, &library, "planar", &planar_points, 2)?;

    let spatial_points = [
        -2.0, -1.0, 0.0, //
        2.0, -1.0, 0.0, //
        -1.0, 2.0, 0.0, //
        0.0, -2.0, 2.0, //
        0.0, 0.0, -2.0, //
        1.0, 1.0, 2.0, //
        2.0, 1.0, 1.0, //
        -2.0, 1.0, 1.0, //
        0.2, 0.1, 0.3, //
        -0.3, -0.2, 0.4, //
        0.1, -0.4, -0.2, //
        0.4, 0.3, -0.1,
    ];
    compare_geometry_case(&bin_dir, &library, "spatial", &spatial_points, 3)?;

    compare_halfspace_intersection(&bin_dir, &library)?;

    println!(
        "Qhull {}: all CLI/API comparisons passed for planar and spatial data.",
        library.version()
    );
    Ok(())
}

fn compare_geometry_case(
    bin_dir: &Path,
    library: &QhullLibrary,
    name: &str,
    points: &[f64],
    dimension: usize,
) -> Result<(), Box<dyn Error>> {
    let point_input = format_points_input(dimension, points);
    compare_convex_hull(bin_dir, library, points, dimension, &point_input)?;
    compare_delaunay(bin_dir, library, points, dimension, &point_input)?;
    compare_voronoi(bin_dir, library, points, dimension, &point_input)?;
    println!("  {name} case: all three geometry APIs match their CLI tools");
    Ok(())
}

fn compare_convex_hull(
    bin_dir: &Path,
    library: &QhullLibrary,
    points: &[f64],
    dimension: usize,
    input: &str,
) -> Result<(), Box<dyn Error>> {
    let cli = run_qhull(bin_dir, "qconvex", &["o"], input)?;
    let (cli_vertices, cli_facets) = parse_off(&cli)?;
    let api = library.convex_hull(points, dimension)?;

    let mut cli_hull_indices: Vec<_> = cli_facets.iter().flatten().copied().collect();
    cli_hull_indices.sort_unstable();
    cli_hull_indices.dedup();
    let cli_hull_vertices: Vec<_> = cli_hull_indices
        .iter()
        .map(|&index| cli_vertices[index].clone())
        .collect();
    assert_same_rows(&cli_hull_vertices, &api.vertices, "convex hull vertices")?;
    let cli_facets: Vec<_> = cli_facets
        .iter()
        .map(|facet| {
            facet
                .iter()
                .map(|&index| cli_vertices[index].clone())
                .collect()
        })
        .collect();
    let api_facets: Vec<_> = api
        .facets
        .iter()
        .map(|facet| {
            facet
                .iter()
                .map(|&index| api.vertices[index].clone())
                .collect()
        })
        .collect();
    assert_same_facets(&cli_facets, &api_facets, "convex hull facets")?;
    println!("    qconvex: matching hull vertices and facets");
    Ok(())
}

fn compare_delaunay(
    bin_dir: &Path,
    library: &QhullLibrary,
    points: &[f64],
    dimension: usize,
    input: &str,
) -> Result<(), Box<dyn Error>> {
    let cli = run_qhull(bin_dir, "qdelaunay", &["Qt", "i"], input)?;
    let cli_simplices = parse_simplices(&cli, dimension + 1)?;
    let api = library.delaunay(points, dimension)?;
    let mut api_simplices = api.simplices;
    for simplex in &mut api_simplices {
        simplex.sort_unstable();
    }
    api_simplices.sort_unstable();

    if cli_simplices != api_simplices {
        return Err(format!(
            "Delaunay simplices differ: CLI {cli_simplices:?}, Rust API {api_simplices:?}"
        )
        .into());
    }
    println!("    qdelaunay: matching simplices");
    Ok(())
}

fn compare_voronoi(
    bin_dir: &Path,
    library: &QhullLibrary,
    points: &[f64],
    dimension: usize,
    input: &str,
) -> Result<(), Box<dyn Error>> {
    let cli = run_qhull(bin_dir, "qvoronoi", &["o", "Fv"], input)?;
    let cli = parse_voronoi(&cli, dimension)?;
    let api = library.voronoi(points, dimension)?;
    compare_voronoi_diagrams(&cli, &api)?;
    println!("    qvoronoi: matching vertices, regions, and ridges");
    Ok(())
}

fn compare_halfspace_intersection(
    bin_dir: &Path,
    library: &QhullLibrary,
) -> Result<(), Box<dyn Error>> {
    // The four inequalities define [-1, 2] x [-0.5, 1.5].
    let planar_halfspaces = [
        1.0, 0.0, -2.0, //
        -1.0, 0.0, -1.0, //
        0.0, 1.0, -1.5, //
        0.0, -1.0, -0.5,
    ];
    compare_halfspaces(
        bin_dir,
        library,
        &planar_halfspaces,
        2,
        &[0.0, 0.0],
        "planar",
    )?;

    // A clipped cube with two additional diagonal constraints.
    let spatial_halfspaces = [
        1.0, 0.0, 0.0, -2.0, //
        -1.0, 0.0, 0.0, -2.0, //
        0.0, 1.0, 0.0, -2.0, //
        0.0, -1.0, 0.0, -2.0, //
        0.0, 0.0, 1.0, -2.0, //
        0.0, 0.0, -1.0, -2.0, //
        1.0, 1.0, 1.0, -2.5, //
        -1.0, -1.0, -1.0, -2.5,
    ];
    compare_halfspaces(
        bin_dir,
        library,
        &spatial_halfspaces,
        3,
        &[0.0, 0.0, 0.0],
        "spatial",
    )?;
    println!("  qhalf: planar and spatial intersections match");
    Ok(())
}

fn compare_halfspaces(
    bin_dir: &Path,
    library: &QhullLibrary,
    halfspaces: &[f64],
    dimension: usize,
    feasible_point: &[f64],
    name: &str,
) -> Result<(), Box<dyn Error>> {
    let input = format_points_input(dimension + 1, halfspaces);
    let feasible_option = format!(
        "H{}",
        feasible_point
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join(",")
    );
    let cli = run_qhull(bin_dir, "qhalf", &[&feasible_option, "Fp"], &input)?;
    let cli_vertices = parse_vertices(&cli, dimension)?;
    let api = library.halfspace_intersection(halfspaces, dimension, feasible_point)?;

    assert_same_rows(
        &cli_vertices,
        &api.vertices,
        &format!("{name} halfspace intersection vertices"),
    )?;
    Ok(())
}
fn qhull_library_name() -> &'static str {
    #[cfg(target_os = "windows")]
    {
        "qhull_r.dll"
    }
    #[cfg(target_os = "macos")]
    {
        "libqhull_r.dylib"
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        "libqhull_r.so"
    }
}

fn executable_path(bin_dir: &Path, name: &str) -> PathBuf {
    bin_dir.join(format!("{name}{}", std::env::consts::EXE_SUFFIX))
}

fn run_qhull(
    bin_dir: &Path,
    executable: &str,
    options: &[&str],
    input: &str,
) -> Result<String, Box<dyn Error>> {
    let path = executable_path(bin_dir, executable);
    let mut child = Command::new(&path)
        .args(options)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()?;
    child
        .stdin
        .take()
        .ok_or_else(|| io::Error::other("could not open Qhull stdin"))?
        .write_all(input.as_bytes())?;
    let output = child.wait_with_output()?;
    if !output.status.success() {
        return Err(format!(
            "{} failed with {}: {}",
            path.display(),
            output.status,
            String::from_utf8_lossy(&output.stderr).trim()
        )
        .into());
    }
    Ok(String::from_utf8(output.stdout)?)
}

fn format_points_input(dimension: usize, coordinates: &[f64]) -> String {
    let row_width = dimension;
    let mut input = format!("{dimension}\n{}\n", coordinates.len() / row_width);
    for row in coordinates.chunks_exact(row_width) {
        input.push_str(
            &row.iter()
                .map(ToString::to_string)
                .collect::<Vec<_>>()
                .join(" "),
        );
        input.push('\n');
    }
    input
}

fn next_token<'a>(
    tokens: &mut impl Iterator<Item = &'a str>,
    name: &str,
) -> Result<&'a str, Box<dyn Error>> {
    tokens
        .next()
        .ok_or_else(|| format!("missing {name} in Qhull output").into())
}

fn parse_usize<'a>(
    tokens: &mut impl Iterator<Item = &'a str>,
    name: &str,
) -> Result<usize, Box<dyn Error>> {
    Ok(next_token(tokens, name)?.parse()?)
}

fn parse_off(output: &str) -> Result<(Vec<Vec<f64>>, Vec<Vec<usize>>), Box<dyn Error>> {
    let mut tokens = output.split_whitespace();
    if tokens.clone().next() == Some("OFF") {
        tokens.next();
    }
    let dimension = parse_usize(&mut tokens, "OFF dimension")?;
    let vertex_count = parse_usize(&mut tokens, "OFF vertex count")?;
    let facet_count = parse_usize(&mut tokens, "OFF facet count")?;
    let _edge_count = parse_usize(&mut tokens, "OFF edge count")?;

    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut vertex = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            vertex.push(next_token(&mut tokens, "OFF coordinate")?.parse()?);
        }
        vertices.push(vertex);
    }

    let mut facets = Vec::with_capacity(facet_count);
    for _ in 0..facet_count {
        let count = parse_usize(&mut tokens, "OFF facet size")?;
        let mut facet = Vec::with_capacity(count);
        for _ in 0..count {
            let index = parse_usize(&mut tokens, "OFF facet index")?;
            if index >= vertex_count {
                return Err("OFF facet index is out of range".into());
            }
            facet.push(index);
        }
        facets.push(facet);
    }
    Ok((vertices, facets))
}

fn parse_simplices(output: &str, simplex_size: usize) -> Result<Vec<Vec<usize>>, Box<dyn Error>> {
    let mut tokens = output.split_whitespace();
    let count = parse_usize(&mut tokens, "simplex count")?;
    let mut simplices = Vec::with_capacity(count);
    for _ in 0..count {
        let mut simplex = Vec::with_capacity(simplex_size);
        for _ in 0..simplex_size {
            simplex.push(parse_usize(&mut tokens, "simplex index")?);
        }
        simplex.sort_unstable();
        simplices.push(simplex);
    }
    simplices.sort_unstable();
    Ok(simplices)
}

fn parse_vertices(output: &str, dimension: usize) -> Result<Vec<Vec<f64>>, Box<dyn Error>> {
    let mut tokens = output.split_whitespace();
    let output_dimension = parse_usize(&mut tokens, "output dimension")?;
    if output_dimension != dimension {
        return Err(format!(
            "output dimension {output_dimension} does not match expected {dimension}"
        )
        .into());
    }
    let count = parse_usize(&mut tokens, "vertex count")?;
    let mut vertices = Vec::with_capacity(count);
    for _ in 0..count {
        let mut vertex = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            vertex.push(next_token(&mut tokens, "vertex coordinate")?.parse()?);
        }
        vertices.push(vertex);
    }
    Ok(vertices)
}

fn parse_voronoi(output: &str, dimension: usize) -> Result<VoronoiDiagram, Box<dyn Error>> {
    let mut tokens = output.split_whitespace();
    let output_dimension = parse_usize(&mut tokens, "Voronoi dimension")?;
    if output_dimension != dimension {
        return Err("Voronoi output dimension mismatch".into());
    }
    let vertex_count = parse_usize(&mut tokens, "Voronoi vertex count")?;
    let region_count = parse_usize(&mut tokens, "Voronoi region count")?;
    let _edge_count = parse_usize(&mut tokens, "Voronoi edge count")?;
    let mut vertices = Vec::with_capacity(vertex_count);
    for _ in 0..vertex_count {
        let mut coordinates = Vec::with_capacity(dimension);
        for _ in 0..dimension {
            coordinates.push(next_token(&mut tokens, "Voronoi coordinate")?.parse::<f64>()?);
        }
        if coordinates.iter().all(|coordinate| *coordinate == -10.101) {
            vertices.push(VoronoiVertex::Infinity);
        } else {
            vertices.push(VoronoiVertex::Finite(coordinates));
        }
    }
    let mut regions = Vec::with_capacity(region_count);
    for _ in 0..region_count {
        let count = parse_usize(&mut tokens, "Voronoi region size")?;
        let mut region = Vec::with_capacity(count);
        for _ in 0..count {
            region.push(parse_usize(&mut tokens, "Voronoi region vertex index")?);
        }
        regions.push(region);
    }
    let ridge_count = parse_usize(&mut tokens, "Voronoi ridge count")?;
    let mut ridges = Vec::with_capacity(ridge_count);
    for _ in 0..ridge_count {
        let count = parse_usize(&mut tokens, "Voronoi ridge size")?;
        if count < 2 {
            return Err("Voronoi ridge has fewer than two sites".into());
        }
        let first_site = parse_usize(&mut tokens, "Voronoi ridge site")?;
        let second_site = parse_usize(&mut tokens, "Voronoi ridge site")?;
        let mut ridge_vertices = Vec::with_capacity(count - 2);
        for _ in 2..count {
            ridge_vertices.push(parse_usize(&mut tokens, "Voronoi ridge vertex")?);
        }
        ridges.push(quickhull::VoronoiRidge {
            sites: [first_site, second_site],
            vertices: ridge_vertices,
        });
    }
    Ok(VoronoiDiagram {
        dimension,
        vertices,
        regions,
        ridges,
        bounded_hyperplanes: Vec::new(),
        unbounded_hyperplanes: Vec::new(),
        infinity_region_index: None,
    })
}

fn compare_voronoi_diagrams(
    cli: &VoronoiDiagram,
    api: &VoronoiDiagram,
) -> Result<(), Box<dyn Error>> {
    if cli.dimension != api.dimension
        || cli.regions != api.regions
        || cli.ridges.len() != api.ridges.len()
        || cli.vertices.len() != api.vertices.len()
    {
        return Err("Voronoi topology differs between CLI and Rust API".into());
    }
    for (index, (cli_vertex, api_vertex)) in cli.vertices.iter().zip(&api.vertices).enumerate() {
        match (cli_vertex, api_vertex) {
            (VoronoiVertex::Infinity, VoronoiVertex::Infinity) => {}
            (VoronoiVertex::Finite(cli), VoronoiVertex::Finite(api)) => {
                assert_close_rows(
                    std::slice::from_ref(cli),
                    std::slice::from_ref(api),
                    &format!("Voronoi vertex {index}"),
                )?;
            }
            _ => return Err(format!("Voronoi vertex kind differs at index {index}").into()),
        }
    }
    for (cli_ridge, api_ridge) in cli.ridges.iter().zip(&api.ridges) {
        if cli_ridge.sites != api_ridge.sites || cli_ridge.vertices != api_ridge.vertices {
            return Err("Voronoi ridge topology differs between CLI and Rust API".into());
        }
    }
    Ok(())
}

fn assert_same_rows(
    expected: &[Vec<f64>],
    actual: &[Vec<f64>],
    name: &str,
) -> Result<(), Box<dyn Error>> {
    if expected.len() != actual.len() {
        return Err(format!(
            "{name} count differs: CLI {}, Rust API {}",
            expected.len(),
            actual.len()
        )
        .into());
    }
    let mut unmatched = actual.to_vec();
    for row in expected {
        let Some(index) = unmatched
            .iter()
            .position(|candidate| rows_close(row, candidate))
        else {
            return Err(format!("{name} differ; missing CLI row {row:?}").into());
        };
        unmatched.swap_remove(index);
    }
    Ok(())
}

fn assert_close_rows(
    expected: &[Vec<f64>],
    actual: &[Vec<f64>],
    name: &str,
) -> Result<(), Box<dyn Error>> {
    if expected.len() == actual.len()
        && expected
            .iter()
            .zip(actual)
            .all(|(left, right)| rows_close(left, right))
    {
        Ok(())
    } else {
        Err(format!("{name} differ: CLI {expected:?}, Rust API {actual:?}").into())
    }
}

fn rows_close(left: &[f64], right: &[f64]) -> bool {
    left.len() == right.len()
        && left.iter().zip(right).all(|(left, right)| {
            (left - right).abs() <= TOLERANCE * (1.0 + left.abs().max(right.abs()))
        })
}

fn assert_same_facets(
    expected: &[Vec<Vec<f64>>],
    actual: &[Vec<Vec<f64>>],
    name: &str,
) -> Result<(), Box<dyn Error>> {
    if expected.len() != actual.len() {
        return Err(format!(
            "{name} count differs: CLI {}, Rust API {}",
            expected.len(),
            actual.len()
        )
        .into());
    }
    let mut unmatched = actual.to_vec();
    for facet in expected {
        let Some(index) = unmatched
            .iter()
            .position(|candidate| same_rows_unordered(facet, candidate))
        else {
            return Err(format!("{name} differ; missing CLI facet {facet:?}").into());
        };
        unmatched.swap_remove(index);
    }
    Ok(())
}

fn same_rows_unordered(left: &[Vec<f64>], right: &[Vec<f64>]) -> bool {
    if left.len() != right.len() {
        return false;
    }
    let mut unmatched = right.to_vec();
    for row in left {
        let Some(index) = unmatched
            .iter()
            .position(|candidate| rows_close(row, candidate))
        else {
            return false;
        };
        unmatched.swap_remove(index);
    }
    true
}
