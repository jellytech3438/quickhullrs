use quickhull::{DelaunayOptions, QhullLibrary, QhullOptions, VoronoiScale};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let library = match std::env::args_os().nth(1) {
        Some(path) => unsafe { QhullLibrary::from_path(path)? },
        None => unsafe { QhullLibrary::new()? },
    };

    let planar_points = [
        -1.0, -1.0, //
        1.0, -1.0, //
        1.0, 1.0, //
        -1.0, 1.0, //
        0.0, 0.0,
    ];
    let planar = library.delaunay(&planar_points, 2)?;
    assert_eq!(planar.dimension, 2);
    assert_eq!(planar.simplices.len(), 4);
    assert!(
        planar.simplices.iter().all(|simplex| {
            simplex.len() == 3 && simplex.iter().all(|&index| index < planar_points.len() / 2)
        }),
        "invalid planar Delaunay simplices: {:?}",
        planar.simplices
    );
    let furthest = library.delaunay_with_options(
        &planar_points,
        2,
        &DelaunayOptions {
            furthest_site: true,
            qhull: QhullOptions {
                joggle: Some(0.0),
                ..QhullOptions::default()
            },
            ..DelaunayOptions::default()
        },
    )?;
    assert!(!furthest.simplices.is_empty());
    assert!(
        furthest.simplices.iter().all(|simplex| {
            simplex.len() == 3 && simplex.iter().all(|&index| index < planar_points.len() / 2)
        }),
        "invalid furthest-site Delaunay simplices: {:?}",
        furthest.simplices
    );

    let extended = library.delaunay_with_options(
        &planar_points,
        2,
        &DelaunayOptions {
            cospherical: true,
            scale: VoronoiScale::UnitCube,
            ..DelaunayOptions::default()
        },
    )?;
    assert!(!extended.simplices.is_empty());

    let random = library.delaunay_with_options(
        &planar_points,
        2,
        &DelaunayOptions {
            random_site: true,
            cospherical: true,
            ..DelaunayOptions::default()
        },
    )?;
    assert!(!random.simplices.is_empty());

    let spatial_points = [
        0.0, 0.0, 0.0, // origin
        1.0, 0.0, 0.0, // x
        0.0, 1.0, 0.0, // y
        0.0, 0.0, 1.0, // z
        0.2, 0.2, 0.2, // interior point
    ];
    let spatial = library.delaunay(&spatial_points, 3)?;
    assert_eq!(spatial.dimension, 3);
    assert_eq!(spatial.simplices.len(), 4);
    assert!(
        spatial.simplices.iter().all(|simplex| {
            simplex.len() == 4
                && simplex
                    .iter()
                    .all(|&index| index < spatial_points.len() / 3)
        }),
        "invalid 3D Delaunay simplices: {:?}",
        spatial.simplices
    );

    println!(
        "Qhull {}: Delaunay checks passed ({} triangles, {} tetrahedra, {} furthest, {} cospherical, {} random-site).",
        library.version(),
        planar.simplices.len(),
        spatial.simplices.len(),
        furthest.simplices.len(),
        extended.simplices.len(),
        random.simplices.len()
    );
    Ok(())
}
