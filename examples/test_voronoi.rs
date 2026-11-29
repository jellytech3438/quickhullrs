use quickhull::{QhullLibrary, VoronoiOptions, VoronoiVertex};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let library = match std::env::args_os().nth(1) {
        Some(path) => unsafe { QhullLibrary::from_path(path)? },
        None => unsafe { QhullLibrary::new()? },
    };

    let planar_sites = [
        -1.0, -1.0, //
        1.0, -1.0, //
        1.0, 1.0, //
        -1.0, 1.0, //
        0.0, 0.0,
    ];
    let planar = library.voronoi(&planar_sites, 2)?;
    assert_eq!(planar.dimension, 2);
    assert_eq!(planar.regions.len(), planar_sites.len() / 2);
    assert!(
        planar
            .vertices
            .iter()
            .any(|vertex| matches!(vertex, VoronoiVertex::Infinity))
    );
    assert!(
        planar
            .ridges
            .iter()
            .all(|ridge| ridge.sites.iter().all(|&site| site < planar.regions.len()))
    );
    let furthest = library.voronoi_with_options(
        &planar_sites,
        2,
        &VoronoiOptions {
            furthest_site: true,
            ..VoronoiOptions::default()
        },
    )?;
    assert_eq!(furthest.regions.len(), planar_sites.len() / 2);
    assert!(!furthest.ridges.is_empty());

    let spatial_sites = [
        0.0, 0.0, 0.0, //
        1.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, //
        0.0, 0.0, 1.0, //
        0.2, 0.2, 0.2,
    ];
    let spatial = library.voronoi(&spatial_sites, 3)?;
    assert_eq!(spatial.dimension, 3);
    assert_eq!(spatial.regions.len(), spatial_sites.len() / 3);
    assert!(
        spatial
            .vertices
            .iter()
            .any(|vertex| matches!(vertex, VoronoiVertex::Infinity))
    );
    assert!(
        spatial
            .ridges
            .iter()
            .all(|ridge| ridge.sites.iter().all(|&site| site < spatial.regions.len()))
    );

    println!(
        "Qhull {}: Voronoi checks passed ({} 2D ridges, {} 3D ridges, {} furthest-site ridges).",
        library.version(),
        planar.ridges.len(),
        spatial.ridges.len(),
        furthest.ridges.len()
    );
    Ok(())
}
