# stock-contour report (worktree stock-contour, branch adaptive-2d/stock-contour)

Status: step 1-4 code committed (compiles: app lib, ui lib). Tests next.
- Model: StockContour::Picked { picks: Vec<GeoSel>, side: StockSide } (types/loop_side.rs); DTO in project/loop_side_dto.rs.
- Geometry: operation/stock_contour_{pick,close,prism,view}.rs. One wiring place for stock: operation/job.rs (prism replaces stock_facets/aabb).
- Region of Outside loops reads the contour via stock_contour::outline (loop_region, loop_arrows).
- Warning::StockDeclared (advisory). Stamp: stock_contour_view::digest + params digest_loops.
- UI: stock_contour_pick.rs (collector), egui_app/stock_contour_section.rs, loop_side_viz outlines.
- MCP: mcp/stock_contour_tool.rs (edit_operation params.stock_contour {model,id,side}; geometry view).
- Decision: docs/decisions/adaptive-stock-contour.md
- Acceptance: tests/acceptance/lower.rs maps Fixture.contour to a DXF chain pick; pins stay ignored.

## Final
Tests green (remote): app lib 11, operations (6 stock contour + 7 loop side), mcp 2, project_roundtrip 3, adaptive_acceptance, ui 6 stock contour + collectors.
Screenshots: reports/stock-contour-shots/{1_armed,2_closed_contour,3_open_chain}.png (evidence test is opt-in, ignored).
Not run: full crate tests, clippy.
