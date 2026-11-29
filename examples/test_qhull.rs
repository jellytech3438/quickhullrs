use quickhull::QhullLibrary;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let library = match std::env::args_os().nth(1) {
        Some(path) => unsafe { QhullLibrary::from_path(path)? },
        None => unsafe { QhullLibrary::new()? },
    };

    let points = [
        0.0, 0.0, 0.0, // origin
        1.0, 0.0, 0.0, // x
        0.0, 1.0, 0.0, // y
        0.0, 0.0, 1.0, // z
        0.2, 0.2, 0.2, // interior point, should not appear in the hull
    ];
    let hull = library.convex_hull(&points, 3)?;
    let planar_points = [
        -1.0, -1.0, //
        1.0, -1.0, //
        1.0, 1.0, //
        -1.0, 1.0, //
        0.0, 0.0, // interior point
    ];
    let planar_hull = library.convex_hull(&planar_points, 2)?;

    println!("Loaded Qhull {}", library.version());
    println!(
        "3D hull: {} vertices, {} facets",
        hull.vertices.len(),
        hull.facets.len()
    );
    println!(
        "2D hull: {} vertices, {} facets",
        planar_hull.vertices.len(),
        planar_hull.facets.len()
    );

    Ok(())
}
