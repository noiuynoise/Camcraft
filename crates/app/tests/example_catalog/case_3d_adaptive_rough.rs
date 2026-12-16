// Provenance: original CamCraft 3D Adaptive catalog contract (3D adaptive
// roughing design, phase 4).
mod catalog_3d_adaptive_rough {
    use super::*;

    #[test]
    #[ignore = "heavy lane (3d/adaptive-rough): a 3D Adaptive over a dome in debug - run with --release -- --ignored"]
    fn regenerates() {
        run_case("3d", "adaptive-rough", "regenerates", regenerate);
    }

    #[test]
    #[ignore = "heavy lane (3d/adaptive-rough): a 3D Adaptive over a dome in debug - run with --release -- --ignored"]
    fn rebuilds() {
        run_case("3d", "adaptive-rough", "rebuilds", rebuild);
    }
}
