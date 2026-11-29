use quickhull::QhullLibrary;

fn contains_vertex(vertices: &[Vec<f64>], expected: &[f64]) -> bool {
    vertices.iter().any(|vertex| {
        vertex.len() == expected.len()
            && vertex
                .iter()
                .zip(expected)
                .all(|(actual, expected)| (actual - expected).abs() < 1e-10)
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let library = match std::env::args_os().nth(1) {
        Some(path) => unsafe { QhullLibrary::from_path(path)? },
        None => unsafe { QhullLibrary::new()? },
    };

    let tetrahedron_points = [
        0.0, 0.0, 0.0, // origin
        1.0, 0.0, 0.0, // x
        0.0, 1.0, 0.0, // y
        0.0, 0.0, 1.0, // z
        0.2, 0.2, 0.2, // interior point
    ];
    let tetrahedron = library.convex_hull(&tetrahedron_points, 3)?;

    assert_eq!(tetrahedron.dimension, 3);
    assert_eq!(tetrahedron.vertices.len(), 4);
    assert_eq!(tetrahedron.facets.len(), 4);
    for expected in [
        &[0.0, 0.0, 0.0][..],
        &[1.0, 0.0, 0.0][..],
        &[0.0, 1.0, 0.0][..],
        &[0.0, 0.0, 1.0][..],
    ] {
        assert!(
            contains_vertex(&tetrahedron.vertices, expected),
            "expected vertex {expected:?} in {:?}",
            tetrahedron.vertices
        );
    }
    assert!(
        tetrahedron
            .facets
            .iter()
            .all(|facet| facet.len() == 3 && facet.iter().all(|&index| index < 4)),
        "unexpected tetrahedron facets: {:?}",
        tetrahedron.facets
    );

    let square_points = [
        -1.0, -1.0, //
        1.0, -1.0, //
        1.0, 1.0, //
        -1.0, 1.0, //
        0.0, 0.0, // interior point
    ];
    let square = library.convex_hull(&square_points, 2)?;

    assert_eq!(square.dimension, 2);
    assert_eq!(square.vertices.len(), 4);
    assert_eq!(square.facets.len(), 4);
    assert!(
        square
            .facets
            .iter()
            .all(|facet| facet.len() == 2 && facet.iter().all(|&index| index < 4)),
        "unexpected square facets: {:?}",
        square.facets
    );

    println!(
        "Qhull {}: 3D tetrahedron and 2D square hull checks passed.",
        library.version()
    );
    Ok(())
}
