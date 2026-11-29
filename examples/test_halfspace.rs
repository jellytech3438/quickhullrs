use quickhull::QhullLibrary;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let library = match std::env::args_os().nth(1) {
        Some(path) => unsafe { QhullLibrary::from_path(path)? },
        None => unsafe { QhullLibrary::new()? },
    };

    // The six inequalities describe the cube [-1, 1]^3.
    let halfspaces = [
        1.0, 0.0, 0.0, -1.0, //
        -1.0, 0.0, 0.0, -1.0, //
        0.0, 1.0, 0.0, -1.0, //
        0.0, -1.0, 0.0, -1.0, //
        0.0, 0.0, 1.0, -1.0, //
        0.0, 0.0, -1.0, -1.0,
    ];
    let intersection = library.halfspace_intersection(&halfspaces, 3, &[0.0, 0.0, 0.0])?;

    assert_eq!(intersection.dimension, 3);
    assert_eq!(intersection.vertices.len(), 8);
    assert!(
        intersection.vertices.iter().all(|vertex| {
            vertex.len() == 3 && vertex.iter().all(|coordinate| coordinate.abs() == 1.0)
        }),
        "unexpected cube vertices: {:?}",
        intersection.vertices
    );

    println!(
        "Qhull {}: halfspace intersection check passed ({} cube vertices).",
        library.version(),
        intersection.vertices.len()
    );
    Ok(())
}
