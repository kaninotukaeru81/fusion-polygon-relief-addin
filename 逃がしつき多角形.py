import adsk.core
import adsk.fusion
import traceback
import math
import time
import os
import struct
import zlib

app = adsk.core.Application.get()
ui = app.userInterface
handlers = []

CMD_ID = 'PolygonReliefCommand'
CMD_NAME = '逃がし付き多角形'
CMD_DESC = '中心・サイズ（外接/内接）・逃がし半径をマウスと数値入力で指定して正多角形を作成します。'
PANEL_ID = 'SketchCreatePanel'

MODE_CIRCUM = '外接円半径 (R)'
MODE_INSCRIB = '内接円半径 (r_in)'

# 状態管理用
state = 0                   # 0: 中心待ち, 1: 半径・角度指定, 2: 逃がし半径指定, 3: 微調整・OK待ち
center_pt = None            # スケッチ座標系での中心点 (Point3D)
center_sketch_pt = None     # スナップした既存のSketchPoint（原点や頂点など）
vertex_pt = None            # 2回目のクリック点（逃がし半径の基準となる頂点）
current_R = 2.5             # 現在の外接円半径 (cm)
current_rot = 0.0           # 現在の回転角度 (rad)
current_r = 0.25            # 現在の逃がし半径 (cm)
typed_str = ''              # マウス移動中のキーボード数値入力バッファ
cg_group = None             # カスタムグラフィックス
last_update_time = 0.0      # フレームレート制限用
is_updating_inputs = False  # ダイアログ書き換え時の二重発火防止

# 計算軽量化用のキャッシュ
cached_basis = None
cached_plane = None


def clear_custom_graphics():
    global cg_group
    if cg_group:
        try:
            cg_group.deleteMe()
        except:
            pass
        cg_group = None


def cache_sketch_geometry(sketch: adsk.fusion.Sketch):
    """スケッチ平面と変換基底を起動時に1回だけキャッシュして軽量化する"""
    global cached_basis, cached_plane
    o = sketch.sketchToModelSpace(adsk.core.Point3D.create(0, 0, 0))
    px = sketch.sketchToModelSpace(adsk.core.Point3D.create(1, 0, 0))
    py = sketch.sketchToModelSpace(adsk.core.Point3D.create(0, 1, 0))
    pz = sketch.sketchToModelSpace(adsk.core.Point3D.create(0, 0, 1))

    ox, oy, oz = o.x, o.y, o.z
    cached_basis = (
        ox, oy, oz,
        px.x - ox, px.y - oy, px.z - oz,
        py.x - ox, py.y - oy, py.z - oz
    )
    normal_model = o.vectorTo(pz)
    cached_plane = adsk.core.Plane.create(o, normal_model)


def get_sketch_point_from_mouse(args: adsk.core.MouseEventArgs, sketch: adsk.fusion.Sketch) -> adsk.core.Point3D:
    if cached_plane is None:
        cache_sketch_geometry(sketch)

    viewport = args.viewport
    camera = viewport.camera

    pt_on_view = viewport.viewToModelSpace(args.viewportPosition)
    if camera.cameraType == adsk.core.CameraTypes.OrthographicCameraType:
        view_dir = camera.eye.vectorTo(camera.target)
        ray = adsk.core.InfiniteLine3D.create(pt_on_view, view_dir)
    else:
        view_dir = camera.eye.vectorTo(pt_on_view)
        ray = adsk.core.InfiniteLine3D.create(camera.eye, view_dir)

    intersect_model = cached_plane.intersectWithLine(ray)
    if intersect_model:
        return sketch.modelToSketchSpace(intersect_model)
    return None


def get_adaptive_snap_step(base_snap: float, viewport: adsk.core.Viewport, is_fine: bool = False) -> float:
    if base_snap <= 1e-6:
        return 0.0

    view_ext = viewport.camera.viewExtents
    target = view_ext / (80.0 if is_fine else 40.0)

    candidates = [0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0]
    adaptive = candidates[0]
    for c in candidates:
        if c <= target:
            adaptive = c
        else:
            break

    max_step = base_snap / 5.0 if is_fine else base_snap
    return min(max_step, adaptive)


def snap_point(pt: adsk.core.Point3D, sketch: adsk.fusion.Sketch, base_snap: float,
               viewport: adsk.core.Viewport, check_existing_pts: bool = False, is_fine: bool = False):
    """
    既存スケッチ点（原点含む）およびグリッド交点へのスナップ処理。
    戻り値: (スナップ後Point3D, スナップ種別 'point'|'grid'|'none', スナップしたSketchPoint)
    """
    view_ext = viewport.camera.viewExtents

    if check_existing_pts:
        pt_threshold = view_ext * 0.018
        best_sp = None
        best_dist = pt_threshold

        origin_sp = sketch.originPoint
        if origin_sp:
            og = origin_sp.geometry
            d0 = math.hypot(pt.x - og.x, pt.y - og.y)
            if d0 <= best_dist:
                best_dist = d0
                best_sp = origin_sp

        pts_col = sketch.sketchPoints
        if pts_col.count <= 300:
            for i in range(pts_col.count):
                sp = pts_col.item(i)
                g = sp.geometry
                d = math.hypot(pt.x - g.x, pt.y - g.y)
                if d < best_dist:
                    best_dist = d
                    best_sp = sp

        if best_sp is not None:
            g = best_sp.geometry
            return adsk.core.Point3D.create(g.x, g.y, 0), 'point', best_sp

    snap_step = get_adaptive_snap_step(base_snap, viewport, is_fine)
    if snap_step > 1e-6:
        gx = round(pt.x / snap_step) * snap_step
        gy = round(pt.y / snap_step) * snap_step
        threshold = min(view_ext * 0.015, snap_step * 0.42)

        if math.hypot(pt.x - gx, pt.y - gy) <= threshold:
            return adsk.core.Point3D.create(gx, gy, 0), 'grid', None

    return pt, 'none', None


def is_inscribed_mode(inputs: adsk.core.CommandInputs) -> bool:
    try:
        dd = adsk.core.DropDownCommandInput.cast(inputs.itemById('size_mode'))
        if dd and dd.selectedItem:
            return dd.selectedItem.name == MODE_INSCRIB
    except:
        pass
    return False


def circum_to_inscribed(R: float, sides: int) -> float:
    return R * math.cos(math.pi / sides)


def inscribed_to_circum(r_in: float, sides: int) -> float:
    cos_val = math.cos(math.pi / sides)
    if abs(cos_val) < 1e-9:
        return r_in
    return r_in / cos_val


def get_max_safe_r(R: float, sides: int) -> float:
    """指定された外接円半径Rと辺の数に対して破綻しない最大の逃がし半径を返す"""
    side_length = 2.0 * R * math.sin(math.pi / sides)
    return max(side_length * 0.42, 1e-5)


def get_clamped_preview_r(R: float, sides: int, r: float) -> float:
    """小さい半径のときも逃がしが消えないようにプレビュー用の逃がし半径を自動調整する"""
    side_length = 2.0 * R * math.sin(math.pi / sides)
    if side_length <= 1e-5:
        return 0.0
    max_auto_r = side_length * 0.22
    if r <= 0:
        return max_auto_r
    return min(r, max_auto_r)


def add_marker_lines(line_coords: list, basis: tuple, sx: float, sy: float, size: float, snap_type: str):
    ox, oy, oz, ux_x, ux_y, ux_z, uy_x, uy_y, uy_z = basis
    s = size
    pts = [
        (sx - s * 1.5, sy), (sx + s * 1.5, sy),
        (sx, sy - s * 1.5), (sx, sy + s * 1.5),
    ]
    if snap_type in ('grid', 'point'):
        pts.extend([
            (sx - s, sy - s), (sx + s, sy - s),
            (sx + s, sy - s), (sx + s, sy + s),
            (sx + s, sy + s), (sx - s, sy + s),
            (sx - s, sy + s), (sx - s, sy - s),
        ])
    if snap_type == 'point':
        s2 = s * 1.45
        pts.extend([
            (sx - s2, sy - s2), (sx + s2, sy - s2),
            (sx + s2, sy - s2), (sx + s2, sy + s2),
            (sx + s2, sy + s2), (sx - s2, sy + s2),
            (sx - s2, sy + s2), (sx - s2, sy - s2),
        ])

    for x, y in pts:
        line_coords.extend([
            ox + x * ux_x + y * uy_x,
            oy + x * ux_y + y * uy_y,
            oz + x * ux_z + y * uy_z
        ])


def add_circle_preview_lines(line_coords: list, basis: tuple, cx0: float, cy0: float, rad: float, segments: int = 36):
    if rad <= 1e-5:
        return
    ox, oy, oz, ux_x, ux_y, ux_z, uy_x, uy_y, uy_z = basis
    px_m = ox + (cx0 + rad) * ux_x + cy0 * uy_x
    py_m = oy + (cx0 + rad) * ux_y + cy0 * uy_y
    pz_m = oz + (cx0 + rad) * ux_z + cy0 * uy_z
    for i in range(1, segments + 1):
        a = 2.0 * math.pi * i / segments
        x = cx0 + rad * math.cos(a)
        y = cy0 + rad * math.sin(a)
        nx_m = ox + x * ux_x + y * uy_x
        ny_m = oy + x * ux_y + y * uy_y
        nz_m = oz + x * ux_z + y * uy_z
        line_coords.extend([px_m, py_m, pz_m, nx_m, ny_m, nz_m])
        px_m, py_m, pz_m = nx_m, ny_m, nz_m


def add_polygon_preview_lines(line_coords: list, basis: tuple, cx0: float, cy0: float, sides: int, R: float, r: float, rot_rad: float):
    side_length = 2.0 * R * math.sin(math.pi / sides)
    if R <= 1e-5:
        return

    safe_r = min(r, side_length * 0.46)
    if safe_r <= 1e-6:
        return

    ox, oy, oz, ux_x, ux_y, ux_z, uy_x, uy_y, uy_z = basis

    vertices = []
    two_pi_div = 2.0 * math.pi / sides
    for i in range(sides):
        angle = rot_rad + two_pi_div * i
        vertices.append((cx0 + R * math.cos(angle), cy0 + R * math.sin(angle)))

    edge_ends = []

    for i in range(sides):
        x1, y1 = vertices[i]
        x2, y2 = vertices[(i + 1) % sides]
        dx, dy = x2 - x1, y2 - y1
        inv_len = 1.0 / math.hypot(dx, dy)
        ux, uy = dx * inv_len, dy * inv_len

        sx, sy = x1 + ux * safe_r, y1 + uy * safe_r
        ex, ey = x2 - ux * safe_r, y2 - uy * safe_r
        edge_ends.append((ex, ey))

        line_coords.extend([
            ox + sx * ux_x + sy * uy_x, oy + sx * ux_y + sy * uy_y, oz + sx * ux_z + sy * uy_z,
            ox + ex * ux_x + ey * uy_x, oy + ex * ux_y + ey * uy_y, oz + ex * ux_z + ey * uy_z
        ])

    sweep_angle = math.pi + two_pi_div
    segments = 10
    step_a = sweep_angle / segments
    for i in range(sides):
        cx, cy = vertices[i]
        ax, ay = edge_ends[(i - 1) % sides]
        start_angle = math.atan2(ay - cy, ax - cx)

        px_m = ox + ax * ux_x + ay * uy_x
        py_m = oy + ax * ux_y + ay * uy_y
        pz_m = oz + ax * ux_z + ay * uy_z
        for s in range(1, segments + 1):
            a = start_angle + step_a * s
            x = cx + safe_r * math.cos(a)
            y = cy + safe_r * math.sin(a)
            nx_m = ox + x * ux_x + y * uy_x
            ny_m = oy + x * ux_y + y * uy_y
            nz_m = oz + x * ux_z + y * uy_z
            line_coords.extend([px_m, py_m, pz_m, nx_m, ny_m, nz_m])
            px_m, py_m, pz_m = nx_m, ny_m, nz_m


def add_billboard_text(cg_grp, text_str: str, pos_m: tuple, size: float, is_highlight: bool = False):
    transform = adsk.core.Matrix3D.create()
    transform.translation = adsk.core.Vector3D.create(pos_m[0], pos_m[1], pos_m[2])
    cg_text = cg_grp.addText(text_str, 'Arial', size, transform)
    cg_text.isBold = is_highlight
    color = adsk.core.Color.create(0, 100, 220, 255) if is_highlight else adsk.core.Color.create(30, 30, 30, 255)
    cg_text.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(color, 1.0)
    billboard = adsk.fusion.CustomGraphicsBillBoard.create(adsk.core.Point3D.create(0, 0, 0))
    billboard.billBoardStyle = adsk.fusion.CustomGraphicsBillBoardStyles.ScreenBillBoardStyle
    cg_text.billBoarding = billboard


def update_overlay(sketch: adsk.fusion.Sketch, cursor_pt: adsk.core.Point3D = None, snap_type: str = 'none',
                   sides: int = 6, R: float = 0.0, r: float = 0.25, rot_rad: float = 0.0, use_inscribed: bool = False):
    global cg_group
    clear_custom_graphics()

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            return
        if cached_basis is None:
            cache_sketch_geometry(sketch)

        root = design.rootComponent
        cg_group = root.customGraphicsGroups.add()
        viewport = app.activeViewport
        view_ext = viewport.camera.viewExtents
        marker_size = view_ext * 0.0075
        text_size = view_ext * 0.025

        basis = cached_basis
        ox, oy, oz, ux_x, ux_y, ux_z, uy_x, uy_y, uy_z = basis

        def to_model(sx, sy):
            return (
                ox + sx * ux_x + sy * uy_x,
                oy + sx * ux_y + sy * uy_y,
                oz + sx * ux_z + sy * uy_z
            )

        if cursor_pt is not None:
            m_coords = []
            add_marker_lines(m_coords, basis, cursor_pt.x, cursor_pt.y, marker_size, snap_type)
            cg_m = cg_group.addLines(adsk.fusion.CustomGraphicsCoordinates.create(m_coords), [], False)
            if snap_type in ('grid', 'point'):
                cg_m.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(
                    adsk.core.Color.create(0, 140, 255, 255), 1.0
                )
                cg_m.weight = 1.2
            else:
                cg_m.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(
                    adsk.core.Color.create(100, 130, 160, 255), 0.85
                )
                cg_m.weight = 1.0

        if state >= 1 and center_pt is not None and R > 1e-5:
            draw_r = get_clamped_preview_r(R, sides, r) if state == 1 else min(r, get_max_safe_r(R, sides))

            poly_coords = []
            add_polygon_preview_lines(poly_coords, basis, center_pt.x, center_pt.y, sides, R, draw_r, rot_rad)
            if poly_coords:
                cg_poly = cg_group.addLines(adsk.fusion.CustomGraphicsCoordinates.create(poly_coords), [], False)
                cg_poly.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(
                    adsk.core.Color.create(0, 120, 255, 255), 1.0
                )
                cg_poly.weight = 1.0

            r_in = circum_to_inscribed(R, sides)
            if use_inscribed and r_in > 1e-5:
                in_coords = []
                add_circle_preview_lines(in_coords, basis, center_pt.x, center_pt.y, r_in)
                if in_coords:
                    cg_in = cg_group.addLines(adsk.fusion.CustomGraphicsCoordinates.create(in_coords), [], False)
                    cg_in.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(
                        adsk.core.Color.create(140, 140, 140, 255), 0.65
                    )
                    cg_in.weight = 1.0

            g_coords = []
            add_marker_lines(g_coords, basis, center_pt.x, center_pt.y, marker_size * 0.75, 'none')

            if use_inscribed:
                mid_angle = rot_rad + (math.pi / sides)
                gx = center_pt.x + r_in * math.cos(mid_angle)
                gy = center_pt.y + r_in * math.sin(mid_angle)
            else:
                gx = center_pt.x + R * math.cos(rot_rad)
                gy = center_pt.y + R * math.sin(rot_rad)

            p1 = to_model(center_pt.x, center_pt.y)
            p2 = to_model(gx, gy)
            g_coords.extend([p1[0], p1[1], p1[2], p2[0], p2[1], p2[2]])

            if state == 2 and vertex_pt is not None:
                add_marker_lines(g_coords, basis, vertex_pt.x, vertex_pt.y, marker_size * 0.75, 'none')
                if cursor_pt is not None:
                    pv = to_model(vertex_pt.x, vertex_pt.y)
                    pc = to_model(cursor_pt.x, cursor_pt.y)
                    g_coords.extend([pv[0], pv[1], pv[2], pc[0], pc[1], pc[2]])

            cg_guide = cg_group.addLines(adsk.fusion.CustomGraphicsCoordinates.create(g_coords), [], False)
            cg_guide.color = adsk.fusion.CustomGraphicsShowThroughColorEffect.create(
                adsk.core.Color.create(100, 100, 100, 255), 0.9
            )
            cg_guide.weight = 1.0

            mid_G = ((p1[0] + p2[0]) * 0.5, (p1[1] + p2[1]) * 0.5, (p1[2] + p2[2]) * 0.5)
            if use_inscribed:
                if state == 1 and typed_str:
                    add_billboard_text(cg_group, f'r_in [{typed_str}] mm', mid_G, text_size, is_highlight=True)
                else:
                    add_billboard_text(cg_group, f'r_in {r_in * 10.0:.2f} mm (幅{r_in * 20.0:.2f})', mid_G, text_size, is_highlight=False)
            else:
                if state == 1 and typed_str:
                    add_billboard_text(cg_group, f'R [{typed_str}] mm', mid_G, text_size, is_highlight=True)
                else:
                    add_billboard_text(cg_group, f'R {R * 10.0:.2f} mm', mid_G, text_size, is_highlight=False)

            if state >= 2 and vertex_pt is not None:
                pv = to_model(vertex_pt.x, vertex_pt.y)
                if state == 2 and cursor_pt is not None:
                    pc = to_model(cursor_pt.x, cursor_pt.y)
                    pos_r = ((pv[0] + pc[0]) * 0.5, (pv[1] + pc[1]) * 0.5, (pv[2] + pc[2]) * 0.5)
                else:
                    pos_r = to_model(vertex_pt.x + draw_r * 1.3, vertex_pt.y + draw_r * 1.3)

                if state == 2 and typed_str:
                    add_billboard_text(cg_group, f'r [{typed_str}] mm', pos_r, text_size, is_highlight=True)
                else:
                    add_billboard_text(cg_group, f'r {draw_r * 10.0:.2f} mm', pos_r, text_size, is_highlight=(state == 2))

        viewport.refresh()
    except:
        pass


def draw_polygon_relief(sketch: adsk.fusion.Sketch, center: adsk.core.Point3D, sides: int, R: float, r: float,
                        rot_rad: float, snapped_sp: adsk.fusion.SketchPoint = None, lock_center: bool = True,
                        use_inscribed: bool = False):
    """
    あとから寸法を変更しても「正多角形の形状」と「中心位置」が崩れない拘束付きで描画する。
    """
    lines = sketch.sketchCurves.sketchLines
    arcs = sketch.sketchCurves.sketchArcs
    circles = sketch.sketchCurves.sketchCircles
    constraints = sketch.geometricConstraints
    dims = sketch.sketchDimensions

    sketch.isComputeDeferred = True
    try:
        # 1. 構築用の基準円を作成（外接円または内接円）
        if use_inscribed:
            r_in = circum_to_inscribed(R, sides)
            guide_circle = circles.addByCenterRadius(center, r_in)
        else:
            guide_circle = circles.addByCenterRadius(center, R)
        guide_circle.isConstruction = True

        # 2. 中心位置の拘束
        if snapped_sp is not None and snapped_sp != guide_circle.centerSketchPoint:
            try:
                constraints.addCoincident(guide_circle.centerSketchPoint, snapped_sp)
            except:
                pass
        elif math.hypot(center.x, center.y) < 1e-4:
            try:
                constraints.addCoincident(guide_circle.centerSketchPoint, sketch.originPoint)
            except:
                pass
        elif lock_center:
            guide_circle.centerSketchPoint.isFixed = True

        # 3. 各頂点の座標を計算
        v_coords = []
        for i in range(sides):
            angle = rot_rad + (2.0 * math.pi * i / sides)
            v_coords.append(adsk.core.Point3D.create(
                center.x + R * math.cos(angle),
                center.y + R * math.sin(angle),
                0
            ))

        # 4. 各頂点の逃がし円弧を作成
        sweep_angle = math.pi + (2.0 * math.pi / sides)
        real_arcs = []
        for i in range(sides):
            prev_v = v_coords[(i - 1) % sides]
            curr_v = v_coords[i]
            dx, dy = prev_v.x - curr_v.x, prev_v.y - curr_v.y
            length = math.hypot(dx, dy)
            ux, uy = dx / length, dy / length

            arc_start = adsk.core.Point3D.create(curr_v.x + ux * r, curr_v.y + uy * r, 0)
            arc = arcs.addByCenterStartSweep(curr_v, arc_start, sweep_angle)
            if not use_inscribed:
                try:
                    constraints.addCoincident(arc.centerSketchPoint, guide_circle)
                except:
                    pass
            real_arcs.append(arc)

        for i in range(1, sides):
            try:
                constraints.addEqual(real_arcs[0], real_arcs[i])
            except:
                pass

        # 5. 実線の辺を円弧の端点同士で繋ぐ
        real_lines = []
        for i in range(sides):
            curr_arc = real_arcs[i]
            next_arc = real_arcs[(i + 1) % sides]
            rl = lines.addByTwoPoints(curr_arc.endSketchPoint, next_arc.startSketchPoint)
            try:
                constraints.addCoincident(curr_arc.centerSketchPoint, rl)
            except:
                pass
            try:
                constraints.addCoincident(next_arc.centerSketchPoint, rl)
            except:
                pass
            if use_inscribed:
                try:
                    constraints.addTangent(rl, guide_circle)
                except:
                    pass
            real_lines.append(rl)

        # 内接円モードでは各辺が内接円に接するため、辺のaddEqualは過剰拘束になりやすいのでスキップ
        if not use_inscribed:
            for i in range(1, sides):
                try:
                    constraints.addEqual(real_lines[0], real_lines[i])
                except:
                    pass

    finally:
        sketch.isComputeDeferred = False

    # 6. 逃がし半径の寸法を1箇所付与
    try:
        offset = max(r * 1.5, 0.2)
        text_pt = adsk.core.Point3D.create(
            v_coords[0].x + offset * math.cos(rot_rad),
            v_coords[0].y + offset * math.sin(rot_rad),
            0
        )
        dims.addRadialDimension(real_arcs[0], text_pt)
    except:
        pass

    # 7. 多角形が縮小時に星型へねじれるのを防ぐため、頂点1の内角を角度寸法でロック
    try:
        v1 = v_coords[1]
        to_cx = center.x - v1.x
        to_cy = center.y - v1.y
        dist_c = math.hypot(to_cx, to_cy)
        if dist_c > 1e-6:
            ang_offset = min(dist_c * 0.35, max(r * 1.5, 0.25))
            ang_pt = adsk.core.Point3D.create(
                v1.x + (to_cx / dist_c) * ang_offset,
                v1.y + (to_cy / dist_c) * ang_offset,
                0
            )
            dims.addAngularDimension(real_lines[0], real_lines[1], ang_pt)
    except:
        pass


def sync_size_input_label(inputs: adsk.core.CommandInputs):
    """選択中のモードに合わせて「サイズ半径」の入力欄のラベルと値を同期する"""
    global is_updating_inputs
    use_in = is_inscribed_mode(inputs)
    size_input = inputs.itemById('size_radius')
    if not size_input:
        return

    is_updating_inputs = True
    try:
        if use_in:
            size_input.name = '内接円半径 (r_in)'
            size_input.value = circum_to_inscribed(current_R, inputs.itemById('sides').value)
        else:
            size_input.name = '外接円半径 (R)'
            size_input.value = current_R
    finally:
        is_updating_inputs = False


def advance_to_state2(cmd: adsk.core.Command, sketch: adsk.fusion.Sketch):
    global state, vertex_pt, typed_str, current_r, is_updating_inputs
    inputs = cmd.commandInputs
    sides = inputs.itemById('sides').value
    use_in = is_inscribed_mode(inputs)
    current_r = get_clamped_preview_r(current_R, sides, inputs.itemById('relief_r').value)

    is_updating_inputs = True
    try:
        inputs.itemById('size_radius').value = circum_to_inscribed(current_R, sides) if use_in else current_R
        inputs.itemById('rotation').value = current_rot
        inputs.itemById('relief_r').value = current_r
    finally:
        is_updating_inputs = False

    vertex_pt = adsk.core.Point3D.create(
        center_pt.x + current_R * math.cos(current_rot),
        center_pt.y + current_R * math.sin(current_rot),
        0
    )
    typed_str = ''
    state = 2
    inputs.itemById('status').formattedText = '<b>3. マウスまたは数字入力で逃がし半径を決め、クリック（またはEnter）してください</b>'

    update_overlay(sketch, cursor_pt=vertex_pt, snap_type='none', sides=sides, R=current_R, r=current_r, rot_rad=current_rot, use_inscribed=use_in)


def advance_to_state3(cmd: adsk.core.Command, sketch: adsk.fusion.Sketch):
    global state, typed_str, is_updating_inputs
    inputs = cmd.commandInputs
    is_updating_inputs = True
    try:
        inputs.itemById('relief_r').value = current_r
    finally:
        is_updating_inputs = False

    typed_str = ''
    state = 3
    inputs.itemById('status').formattedText = '<b>4. 必要なら数値を微調整し、OK（またはEnter）で確定してください</b>'
    cmd.doExecutePreview()


class KeyDownHandler(adsk.core.KeyboardEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.KeyboardEventArgs):
        global typed_str, current_R, current_r
        try:
            if state not in (1, 2) or center_pt is None:
                return

            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                return

            code = args.keyCode
            cmd = args.firingEvent.sender
            inputs = cmd.commandInputs
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)

            if 48 <= code <= 57:
                typed_str += chr(code)
            elif code == 46:
                if '.' not in typed_str:
                    typed_str = (typed_str or '0') + '.'
            elif code in (8, 16777219):
                typed_str = typed_str[:-1]
            elif code in (13, 16777220, 16777221):
                if state == 1 and current_R > 1e-5:
                    advance_to_state2(cmd, sketch)
                elif state == 2 and current_r > 1e-6:
                    advance_to_state3(cmd, sketch)
                return
            else:
                return

            if typed_str:
                try:
                    val_cm = float(typed_str) / 10.0
                    if val_cm > 1e-5:
                        if state == 1:
                            current_R = inscribed_to_circum(val_cm, sides) if use_in else val_cm
                        elif state == 2:
                            current_r = min(val_cm, get_max_safe_r(current_R, sides))
                except ValueError:
                    pass

            r_draw = current_r if state == 2 else inputs.itemById('relief_r').value
            update_overlay(sketch, cursor_pt=None, snap_type='none', sides=sides, R=current_R, r=r_draw, rot_rad=current_rot, use_inscribed=use_in)
        except:
            pass


class MouseDownHandler(adsk.core.MouseEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.MouseEventArgs):
        global state, center_pt, center_sketch_pt, current_R, current_rot, current_r, typed_str
        try:
            if args.button != adsk.core.MouseButtons.LeftMouseButton:
                return

            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                return

            raw_pt = get_sketch_point_from_mouse(args, sketch)
            if not raw_pt:
                return

            cmd = args.firingEvent.sender
            inputs = cmd.commandInputs
            base_snap = inputs.itemById('snap_step').value
            pt, snap_type, sp = snap_point(
                raw_pt, sketch, base_snap, args.viewport,
                check_existing_pts=(state == 0), is_fine=(state == 2)
            )
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)

            if state == 0:
                center_pt = pt
                center_sketch_pt = sp
                typed_str = ''
                state = 1
                if use_in:
                    inputs.itemById('status').formattedText = '<b>2. マウスまたは数字入力で内接円半径（二面幅の半分）を決め、クリック（またはEnter）してください</b>'
                else:
                    inputs.itemById('status').formattedText = '<b>2. マウスまたは数字入力で外接円半径を決め、クリック（またはEnter）してください</b>'
                update_overlay(sketch, cursor_pt=pt, snap_type=snap_type, use_inscribed=use_in)

            elif state == 1:
                dx = pt.x - center_pt.x
                dy = pt.y - center_pt.y
                dist_mouse = math.hypot(dx, dy)
                if dist_mouse > 1e-5:
                    if use_in:
                        current_rot = math.atan2(dy, dx) - (math.pi / sides)
                        if not typed_str:
                            current_R = inscribed_to_circum(dist_mouse, sides)
                    else:
                        current_rot = math.atan2(dy, dx)
                        if not typed_str:
                            current_R = dist_mouse

                if current_R > 1e-5:
                    advance_to_state2(cmd, sketch)

            elif state == 2 and vertex_pt is not None:
                max_r = get_max_safe_r(current_R, sides)

                r_mouse = math.hypot(pt.x - vertex_pt.x, pt.y - vertex_pt.y)
                if not typed_str and r_mouse > 1e-6:
                    current_r = min(r_mouse, max_r)

                if current_r > 1e-6:
                    advance_to_state3(cmd, sketch)
        except:
            pass


class MouseMoveHandler(adsk.core.MouseEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.MouseEventArgs):
        global current_R, current_rot, current_r, last_update_time
        try:
            if state == 3:
                return

            now = time.perf_counter()
            if now - last_update_time < 0.033:
                return
            last_update_time = now

            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                return

            raw_pt = get_sketch_point_from_mouse(args, sketch)
            if not raw_pt:
                return

            cmd = args.firingEvent.sender
            inputs = cmd.commandInputs
            base_snap = inputs.itemById('snap_step').value
            pt, snap_type, _ = snap_point(
                raw_pt, sketch, base_snap, args.viewport,
                check_existing_pts=(state == 0), is_fine=(state == 2)
            )
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)

            if state == 0:
                update_overlay(sketch, cursor_pt=pt, snap_type=snap_type, use_inscribed=use_in)

            elif state == 1 and center_pt is not None:
                dx = pt.x - center_pt.x
                dy = pt.y - center_pt.y
                dist_mouse = math.hypot(dx, dy)
                if dist_mouse > 1e-5:
                    if use_in:
                        current_rot = math.atan2(dy, dx) - (math.pi / sides)
                        if not typed_str:
                            current_R = inscribed_to_circum(dist_mouse, sides)
                    else:
                        current_rot = math.atan2(dy, dx)
                        if not typed_str:
                            current_R = dist_mouse

                r = inputs.itemById('relief_r').value
                update_overlay(sketch, cursor_pt=pt, snap_type=snap_type, sides=sides, R=current_R, r=r, rot_rad=current_rot, use_inscribed=use_in)

            elif state == 2 and vertex_pt is not None:
                max_r = get_max_safe_r(current_R, sides)
                r_mouse = math.hypot(pt.x - vertex_pt.x, pt.y - vertex_pt.y)
                if not typed_str and r_mouse > 1e-6:
                    current_r = min(r_mouse, max_r)

                update_overlay(sketch, cursor_pt=pt, snap_type=snap_type, sides=sides, R=current_R, r=current_r, rot_rad=current_rot, use_inscribed=use_in)
        except:
            pass


class InputChangedHandler(adsk.core.InputChangedEventHandler):
    """モード切替・辺数変更・半径縮小時の同期処理"""
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.InputChangedEventArgs):
        global is_updating_inputs, current_R
        try:
            if is_updating_inputs:
                return

            changed_id = args.input.id
            inputs = args.inputs
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)

            if changed_id == 'size_mode':
                sync_size_input_label(inputs)
                if state >= 1 and center_pt is not None:
                    sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
                    if sketch:
                        r = inputs.itemById('relief_r').value
                        rot = inputs.itemById('rotation').value
                        update_overlay(sketch, cursor_pt=None, snap_type='none', sides=sides, R=current_R, r=r, rot_rad=rot, use_inscribed=use_in)

            elif changed_id == 'size_radius' and state >= 3:
                val = inputs.itemById('size_radius').value
                if val > 1e-5:
                    current_R = inscribed_to_circum(val, sides) if use_in else val
                    max_r = get_max_safe_r(current_R, sides)
                    r_input = inputs.itemById('relief_r')
                    if r_input.value > max_r:
                        is_updating_inputs = True
                        try:
                            r_input.value = max_r
                        finally:
                            is_updating_inputs = False

            elif changed_id == 'sides' and state >= 3:
                val = inputs.itemById('size_radius').value
                if val > 1e-5:
                    current_R = inscribed_to_circum(val, sides) if use_in else val
                max_r = get_max_safe_r(current_R, sides)
                r_input = inputs.itemById('relief_r')
                if r_input.value > max_r:
                    is_updating_inputs = True
                    try:
                        r_input.value = max_r
                    finally:
                        is_updating_inputs = False
        except:
            pass


class CommandPreviewHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.CommandEventArgs):
        global vertex_pt, current_R
        try:
            if state < 3 or center_pt is None:
                return

            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                return

            inputs = args.command.commandInputs
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)
            raw_size = inputs.itemById('size_radius').value
            R = inscribed_to_circum(raw_size, sides) if use_in else raw_size
            current_R = R

            r = inputs.itemById('relief_r').value
            rot_rad = inputs.itemById('rotation').value

            vertex_pt = adsk.core.Point3D.create(
                center_pt.x + R * math.cos(rot_rad),
                center_pt.y + R * math.sin(rot_rad),
                0
            )
            update_overlay(sketch, cursor_pt=None, snap_type='none', sides=sides, R=R, r=r, rot_rad=rot_rad, use_inscribed=use_in)
        except:
            pass


class CommandValidateInputsHandler(adsk.core.ValidateInputsEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.ValidateInputsEventArgs):
        try:
            if state < 3 or not center_pt:
                args.areInputsValid = False
                return

            inputs = args.inputs
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)
            raw_size = inputs.itemById('size_radius').value
            R = inscribed_to_circum(raw_size, sides) if use_in else raw_size
            r = inputs.itemById('relief_r').value

            side_length = 2.0 * R * math.sin(math.pi / sides)
            if R <= 0 or r <= 0 or r >= (side_length / 2.0) - 1e-6:
                args.areInputsValid = False
            else:
                args.areInputsValid = True
        except:
            args.areInputsValid = False


class CommandExecuteHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.CommandEventArgs):
        try:
            clear_custom_graphics()
            if state < 3 or not center_pt:
                return

            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                return

            inputs = args.command.commandInputs
            sides = inputs.itemById('sides').value
            use_in = is_inscribed_mode(inputs)
            raw_size = inputs.itemById('size_radius').value
            R = inscribed_to_circum(raw_size, sides) if use_in else raw_size

            r = inputs.itemById('relief_r').value
            rot_rad = inputs.itemById('rotation').value
            lock_center = inputs.itemById('lock_center').value

            side_length = 2.0 * R * math.sin(math.pi / sides)
            if R <= 0 or r <= 0 or r >= (side_length / 2.0) - 1e-6:
                return

            draw_polygon_relief(sketch, center_pt, sides, R, r, rot_rad, center_sketch_pt, lock_center, use_in)
        except:
            ui.messageBox('描画エラー:\n{}'.format(traceback.format_exc()))


class CommandDestroyHandler(adsk.core.CommandEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.CommandEventArgs):
        global cached_basis, cached_plane, center_sketch_pt
        clear_custom_graphics()
        cached_basis = None
        cached_plane = None
        center_sketch_pt = None


class CommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def __init__(self):
        super().__init__()

    def notify(self, args: adsk.core.CommandCreatedEventArgs):
        global state, center_pt, center_sketch_pt, vertex_pt, typed_str, last_update_time, cached_basis, cached_plane
        try:
            sketch = adsk.fusion.Sketch.cast(app.activeEditObject)
            if not sketch:
                ui.messageBox('スケッチを編集中の状態で実行してください。')
                return

            state = 0
            center_pt = None
            center_sketch_pt = None
            vertex_pt = None
            typed_str = ''
            last_update_time = 0.0
            cached_basis = None
            cached_plane = None
            clear_custom_graphics()
            cache_sketch_geometry(sketch)

            cmd = args.command
            inputs = cmd.commandInputs

            inputs.addTextBoxCommandInput('status', '', '<b>1. スケッチ上で中心点をクリックしてください</b>', 2, True)
            inputs.addIntegerSpinnerCommandInput('sides', '辺の数', 3, 100, 1, 6)

            mode_dd = inputs.addDropDownCommandInput('size_mode', 'サイズ基準', adsk.core.DropDownStyles.TextListDropDownStyle)
            mode_dd.listItems.add(MODE_CIRCUM, True)
            mode_dd.listItems.add(MODE_INSCRIB, False)

            inputs.addValueInput('size_radius', '外接円半径 (R)', 'mm', adsk.core.ValueInput.createByString('25 mm'))
            inputs.addValueInput('relief_r', '逃がし半径', 'mm', adsk.core.ValueInput.createByString('2.5 mm'))
            inputs.addValueInput('rotation', '回転角度', 'deg', adsk.core.ValueInput.createByString('0 deg'))
            inputs.addValueInput('snap_step', '最大スナップ間隔', 'mm', adsk.core.ValueInput.createByString('5 mm'))
            inputs.addBoolValueInput('lock_center', '中心を固定', True, '', True)

            on_execute = CommandExecuteHandler()
            cmd.execute.add(on_execute)
            handlers.append(on_execute)

            on_preview = CommandPreviewHandler()
            cmd.executePreview.add(on_preview)
            handlers.append(on_preview)

            on_validate = CommandValidateInputsHandler()
            cmd.validateInputs.add(on_validate)
            handlers.append(on_validate)

            on_changed = InputChangedHandler()
            cmd.inputChanged.add(on_changed)
            handlers.append(on_changed)

            on_destroy = CommandDestroyHandler()
            cmd.destroy.add(on_destroy)
            handlers.append(on_destroy)

            on_down = MouseDownHandler()
            cmd.mouseDown.add(on_down)
            handlers.append(on_down)

            on_move = MouseMoveHandler()
            cmd.mouseMove.add(on_move)
            handlers.append(on_move)

            on_key = KeyDownHandler()
            cmd.keyDown.add(on_key)
            handlers.append(on_key)

        except:
            ui.messageBox('UI作成エラー:\n{}'.format(traceback.format_exc()))


def ensure_icon_resources() -> str:
    """アドインのフォルダ内に専用アイコン（16x16 / 32x32 PNG）を自動生成する"""
    res_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'resources')
    os.makedirs(res_dir, exist_ok=True)

    def make_png(size: int) -> bytes:
        cx = cy = (size - 1) / 2.0
        R = size * 0.33
        r = size * 0.085
        stroke = max(1.1, size * 0.065)

        verts = [
            (cx + R * math.cos(i * math.pi / 3.0), cy + R * math.sin(i * math.pi / 3.0))
            for i in range(6)
        ]
        normals = []
        for i in range(6):
            x1, y1 = verts[i]
            x2, y2 = verts[(i + 1) % 6]
            dx, dy = x2 - x1, y2 - y1
            L = math.hypot(dx, dy)
            normals.append((dy / L, -dx / L))

        raw = bytearray()
        for y in range(size):
            raw.append(0)
            for x in range(size):
                d_hex = max((x - verts[i][0]) * normals[i][0] + (y - verts[i][1]) * normals[i][1] for i in range(6))
                d_circ = min(math.hypot(x - vx, y - vy) - r for vx, vy in verts)
                d = min(d_hex, d_circ)

                edge_dist = abs(d) - stroke * 0.5
                if edge_dist <= 0.7:
                    alpha = int(max(0.0, min(1.0, 0.7 - edge_dist)) * 255)
                    if d < 0:
                        alpha = max(alpha, 65)
                    raw.extend((45, 170, 255, alpha))
                elif d < 0:
                    raw.extend((45, 170, 255, 65))
                else:
                    raw.extend((0, 0, 0, 0))

        def chunk(tag: bytes, data: bytes) -> bytes:
            return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)

        ihdr = struct.pack('>IIBBBBB', size, size, 8, 6, 0, 0, 0)
        return (
            b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', ihdr)
            + chunk(b'IDAT', zlib.compress(bytes(raw), 9))
            + chunk(b'IEND', b'')
        )

    for sz in (16, 32):
        path = os.path.join(res_dir, f'{sz}x{sz}.png')
        if not os.path.exists(path):
            with open(path, 'wb') as f:
                f.write(make_png(sz))

    return res_dir


def run(context):
    try:
        sketch_panel = ui.allToolbarPanels.itemById(PANEL_ID)
        if sketch_panel:
            old_ctrl = sketch_panel.controls.itemById(CMD_ID)
            if old_ctrl:
                old_ctrl.deleteMe()

        cmd_def = ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()

        res_folder = ensure_icon_resources()
        cmd_def = ui.commandDefinitions.addButtonDefinition(CMD_ID, CMD_NAME, CMD_DESC, res_folder)

        on_command_created = CommandCreatedHandler()
        cmd_def.commandCreated.add(on_command_created)
        handlers.append(on_command_created)

        if sketch_panel:
            sketch_panel.controls.addCommand(cmd_def)
    except:
        ui.messageBox('起動エラー:\n{}'.format(traceback.format_exc()))


def stop(context):
    try:
        clear_custom_graphics()
        sketch_panel = ui.allToolbarPanels.itemById(PANEL_ID)
        if sketch_panel:
            control = sketch_panel.controls.itemById(CMD_ID)
            if control:
                control.deleteMe()

        cmd_def = ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()

        handlers.clear()
    except:
        ui.messageBox('停止エラー:\n{}'.format(traceback.format_exc()))