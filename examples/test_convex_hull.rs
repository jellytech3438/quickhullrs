use quickhull::{ConvexHullOptions, QhullLibrary, QhullOptions, QhullTraceOptions};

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
    assert_eq!(tetrahedron.facet_normals.len(), 4);
    assert_eq!(tetrahedron.facet_offsets.len(), 4);
    assert_eq!(tetrahedron.facet_neighbors.len(), 4);
    assert_eq!(tetrahedron.point_facets.len(), 5);
    assert_eq!(tetrahedron.facet_identifiers.len(), 4);
    assert_eq!(tetrahedron.triangulated_facets.len(), 4);
    assert_eq!(tetrahedron.triangulated_vertices.len(), 5);
    assert!(tetrahedron.triangulated_edge_count >= 6);
    assert_eq!(tetrahedron.facet_areas.len(), 4);
    assert_eq!(tetrahedron.facet_centrums.len(), 4);
    assert_eq!(tetrahedron.facet_inner_planes.len(), 4);
    assert_eq!(tetrahedron.facet_outer_planes.len(), 4);
    assert!(tetrahedron.facet_areas.iter().all(|&area| area > 0.0));
    assert!(
        tetrahedron
            .facet_centrums
            .iter()
            .all(|centrum| centrum.len() == 3)
    );
    assert!(
        tetrahedron
            .facet_inner_planes
            .iter()
            .all(|plane| plane.normal.len() == 3)
    );
    assert!(
        tetrahedron
            .facet_outer_planes
            .iter()
            .all(|plane| plane.normal.len() == 3)
    );
    assert!(tetrahedron.point_facets[4].is_empty());
    assert!(
        (tetrahedron.surface_area - (3.0 + 3.0_f64.sqrt()) / 2.0).abs() < 1e-10,
        "unexpected tetrahedron surface area: {}",
        tetrahedron.surface_area
    );
    assert!(
        (tetrahedron.volume - 1.0 / 6.0).abs() < 1e-10,
        "unexpected tetrahedron volume: {}",
        tetrahedron.volume
    );
    for (facet_index, facet) in tetrahedron.facets.iter().enumerate() {
        let normal = &tetrahedron.facet_normals[facet_index];
        let offset = tetrahedron.facet_offsets[facet_index];
        let norm = normal.iter().map(|value| value * value).sum::<f64>().sqrt();
        assert!((norm - 1.0).abs() < 1e-10);
        assert!(
            facet.iter().all(|&vertex_index| {
                (normal
                    .iter()
                    .zip(&tetrahedron.vertices[vertex_index])
                    .map(|(n, x)| n * x)
                    .sum::<f64>()
                    + offset)
                    .abs()
                    < 1e-10
            }),
            "facet normal/offset does not describe facet {facet_index}"
        );
        assert!(
            tetrahedron.facet_neighbors[facet_index]
                .iter()
                .all(|&neighbor| {
                    neighbor < 0
                        || ((neighbor as usize) < tetrahedron.facets.len()
                            && (neighbor as usize) != facet_index)
                })
        );
    }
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
    assert_eq!(square.facet_normals.len(), 4);
    assert_eq!(square.facet_offsets.len(), 4);
    assert_eq!(square.facet_neighbors.len(), 4);
    assert_eq!(square.point_facets.len(), 5);
    assert_eq!(square.facet_identifiers.len(), 4);
    assert_eq!(square.triangulated_facets.len(), 4);
    assert_eq!(square.triangulated_vertices.len(), 5);
    assert!(square.triangulated_edge_count >= 4);
    assert!(square.point_facets[4].is_empty());
    let coplanar_square = library.convex_hull_with_options(
        &square_points,
        2,
        &ConvexHullOptions {
            qhull: QhullOptions {
                keep_coplanar: true,
                keep_interior: true,
                ..QhullOptions::default()
            },
            ..ConvexHullOptions::default()
        },
    )?;
    assert_eq!(coplanar_square.facet_assigned_points.len(), 4);
    assert!(
        coplanar_square
            .facet_assigned_points
            .iter()
            .flatten()
            .any(|&point| point == 4)
    );

    let good_square = library.convex_hull_with_options(
        &square_points,
        2,
        &ConvexHullOptions {
            qhull: QhullOptions {
                good_facet_point: Some(0),
                print_good_facets: true,
                print_good_neighbors: true,
                suppress_precision_errors: true,
                trace: QhullTraceOptions {
                    verify: true,
                    ..QhullTraceOptions::default()
                },
                ..QhullOptions::default()
            },
            ..ConvexHullOptions::default()
        },
    )?;
    assert!(!good_square.facets.is_empty());

    assert!((square.surface_area - 8.0).abs() < 1e-10);
    assert!((square.volume - 4.0).abs() < 1e-10);
    assert!(
        square
            .facets
            .iter()
            .all(|facet| facet.len() == 2 && facet.iter().all(|&index| index < 4)),
        "unexpected square facets: {:?}",
        square.facets
    );

    let cube_points = [
        -1.0, -1.0, -1.0, //
        1.0, -1.0, -1.0, //
        1.0, 1.0, -1.0, //
        -1.0, 1.0, -1.0, //
        -1.0, -1.0, 1.0, //
        1.0, -1.0, 1.0, //
        1.0, 1.0, 1.0, //
        -1.0, 1.0, 1.0,
    ];
    let merged_cube = library.convex_hull(&cube_points, 3)?;
    let filtered_cube = library.convex_hull_with_options(
        &cube_points,
        3,
        &ConvexHullOptions {
            qhull: QhullOptions {
                largest_good_facets: Some(2),
                minimum_good_facet_area: Some(1.0),
                drop_normal_below: vec![quickhull::FacetNormalFilter {
                    coordinate: 0,
                    threshold: -0.5,
                }],
                print_good_neighbors: true,
                ..QhullOptions::default()
            },
            ..ConvexHullOptions::default()
        },
    )?;
    assert!(!filtered_cube.facets.is_empty());
    let triangulated_cube = library.convex_hull_with_options(
        &cube_points,
        3,
        &ConvexHullOptions {
            triangulate: true,
            qhull: QhullOptions {
                max_roundoff: Some(1e-6),
                ..QhullOptions::default()
            },
        },
    )?;
    let controlled_cube = library.convex_hull_with_options(
        &cube_points,
        3,
        &ConvexHullOptions {
            qhull: QhullOptions {
                random_rotation: Some(7),
                postmerge_centrum: Some(1e-10),
                postmerge_max_angle: Some(0.99),
                force_output: true,
                suppress_precision_errors: true,
                trace: QhullTraceOptions {
                    verify: true,
                    collect_statistics: true,
                    ..QhullTraceOptions::default()
                },
                ..QhullOptions::default()
            },
            ..ConvexHullOptions::default()
        },
    )?;
    assert_eq!(controlled_cube.dimension, 3);

    assert_eq!(merged_cube.facets.len(), 6);
    assert_eq!(merged_cube.facet_identifiers.len(), 6);
    assert_eq!(triangulated_cube.facets.len(), 12);
    assert_eq!(triangulated_cube.facet_identifiers.len(), 12);
    assert_eq!(triangulated_cube.triangulated_vertices.len(), 8);
    assert_eq!(triangulated_cube.facet_areas.len(), 12);
    assert_eq!(triangulated_cube.facet_centrums.len(), 12);
    assert_eq!(triangulated_cube.facet_inner_planes.len(), 12);
    assert_eq!(triangulated_cube.facet_outer_planes.len(), 12);
    assert!((triangulated_cube.surface_area - 24.0).abs() < 1e-10);
    assert!((triangulated_cube.volume - 8.0).abs() < 1e-10);

    println!(
        "Qhull {}: hull geometry, metadata, measures, and Qt checks passed.",
        library.version()
    );
    Ok(())
}
