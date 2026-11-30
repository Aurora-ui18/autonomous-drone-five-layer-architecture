# -*- coding: utf-8 -*-
"""场地几何与宏格口径的一致性测试。

这些测试的目的不是「跑通代码」，而是钉住两个容易被改坏的契约：

1. ``uav_interfaces`` 是几何的唯一真相源，``path_planner`` 不得另立一套；
2. 规划出的航点必须真的落在场地内。

历史问题：``path_planner`` 的模块 docstring 曾把 G 题场地写成 40dm×48dm、
5 列×6 行、宏格「中心」坐标 X=4,12,20,28,36，与 ``uav_interfaces`` 的
48dm×40dm、6 列×5 行、左下角坐标 x=col*8 互相矛盾。下面的
``test_macro_cell_coords_agree_between_modules`` 就是为此写的。
"""
import ast
import inspect

import pytest

import path_planner as pp
import uav_interfaces as ui


# ---------------------------------------------------------------------------
# G 题：场地与宏格
# ---------------------------------------------------------------------------
def test_g_field_matches_between_modules():
    """两个模块对 G 题场地的描述必须完全一致。"""
    # uav_interfaces 是唯一真相源
    assert ui.G_FIELD_WIDTH_DM == 48
    assert ui.G_FIELD_DEPTH_DM == 40
    assert ui.G_CELL_SIZE_DM == 8

    # path_planner 的栅格常量必须能由上述三者推出，不得独立取值
    assert pp.G_CELL_SIZE_DM == ui.G_CELL_SIZE_DM
    assert pp.G_PATROL_COLS == ui.G_FIELD_WIDTH_DM // ui.G_CELL_SIZE_DM == 6
    assert pp.G_PATROL_ROWS == ui.G_FIELD_DEPTH_DM // ui.G_CELL_SIZE_DM == 5


def test_macro_cell_coords_agree_between_modules():
    """同一宏格在两个模块里必须算出同一个坐标（抓转置/偏移不一致）。"""
    for col in range(pp.G_PATROL_COLS):
        for row in range(pp.G_PATROL_ROWS):
            assert ui.macro_cell_to_xy_dm(col, row) == (
                col * pp.G_CELL_SIZE_DM,
                row * pp.G_CELL_SIZE_DM,
            )


def test_xy_to_macro_cell_roundtrip():
    """整格采样点往返转换应还原原宏格。"""
    for col in range(pp.G_PATROL_COLS):
        for row in range(pp.G_PATROL_ROWS):
            x, y = ui.macro_cell_to_xy_dm(col, row)
            assert ui.xy_to_macro_cell(x, y) == (col, row)


def test_xy_to_macro_cell_clamps_out_of_field():
    """越界坐标应被夹到场地内，而不是产生非法宏格。"""
    assert ui.xy_to_macro_cell(-5.0, -5.0) == (0, 0)
    assert ui.xy_to_macro_cell(999.0, 999.0) == (
        pp.G_PATROL_COLS - 1,
        pp.G_PATROL_ROWS - 1,
    )


# ---------------------------------------------------------------------------
# G 题：全覆盖航点
# ---------------------------------------------------------------------------
@pytest.fixture(scope="module")
def g_route():
    return pp.plan_coverage_route_g()


def test_g_route_covers_every_cell_once(g_route):
    """30 个宏格各出现且仅出现一次。"""
    cells = [wp[3] for wp in g_route]
    assert len(cells) == pp.G_PATROL_COLS * pp.G_PATROL_ROWS == 30
    assert len(set(cells)) == 30
    assert set(cells) == {
        "C{}R{}".format(col, row)
        for col in range(pp.G_PATROL_COLS)
        for row in range(pp.G_PATROL_ROWS)
    }


def test_g_route_stays_inside_field(g_route):
    """每个航点连同其 8dm 宏格都必须完整落在 48dm×40dm 场地内。"""
    for x, y, _z, cell in g_route:
        assert 0 <= x and x + pp.G_CELL_SIZE_DM <= ui.G_FIELD_WIDTH_DM, cell
        assert 0 <= y and y + pp.G_CELL_SIZE_DM <= ui.G_FIELD_DEPTH_DM, cell


def test_g_route_holds_patrol_height(g_route):
    for _x, _y, z, _cell in g_route:
        assert z == ui.G_PATROL_HEIGHT_DM


def test_g_route_steps_are_eight_dm(g_route):
    """蛇形（含折返）相邻航点间距恒为一个宏格边长 8dm。"""
    for prev, cur in zip(g_route, g_route[1:]):
        dist = ((cur[0] - prev[0]) ** 2 + (cur[1] - prev[1]) ** 2) ** 0.5
        assert dist == pp.G_CELL_SIZE_DM


def test_g_route_alternates_direction_per_column(g_route):
    """偶数列 Y 递增、奇数列 Y 递减。"""
    for col in range(pp.G_PATROL_COLS):
        ys = [wp[1] for wp in g_route if wp[3].startswith("C{}R".format(col))]
        expected = [row * pp.G_CELL_SIZE_DM for row in range(pp.G_PATROL_ROWS)]
        assert ys == (expected if col % 2 == 0 else expected[::-1])


def test_validate_coverage_route_accepts_own_output(g_route):
    ok, problems = pp.validate_coverage_route(g_route)
    assert ok, problems


def test_validate_coverage_route_rejects_incomplete():
    ok, problems = pp.validate_coverage_route(pp.plan_coverage_route_g()[:10])
    assert not ok
    assert any("未覆盖宏格" in p for p in problems)


# ---------------------------------------------------------------------------
# D 题：场地与禁飞区
# ---------------------------------------------------------------------------
def test_d_field_matches_between_modules():
    assert pp.D_GRID_COLS == ui.D_GRID_COLS == 10
    assert pp.D_GRID_ROWS == ui.D_GRID_ROWS == 8
    assert pp.D_CELL_SIZE_DM == ui.D_CELL_SIZE_DM == 5
    assert ui.D_GRID_COLS * ui.D_CELL_SIZE_DM == ui.D_FIELD_WIDTH_DM
    assert ui.D_GRID_ROWS * ui.D_CELL_SIZE_DM == ui.D_FIELD_DEPTH_DM
    assert pp.D_FLIGHT_HEIGHT_DM == ui.D_FLIGHT_HEIGHT_M * 10.0


def test_no_fly_fallback_matches_source_of_truth():
    """path_planner 的离线兜底禁飞区必须与 uav_interfaces 完全一致。

    兜底副本只在 import 失败时生效，但一旦漂移，A* 就会在无 ROS 环境
    里穿禁飞区——这类偏差在真机上表现为「偶发穿墙」，极难现场定位。
    """
    assert len(ui.NO_FLY_ZONE_SET) == 20
    assert pp._D_NO_FLY_ZONES == ui.NO_FLY_ZONE_SET

    # 上一行在 import 成功时恒等，测不到那份「手抄副本」。真正的风险
    # 在 try/except 里：无 ROS 环境下它就是唯一真相，所以从源码里把
    # 字面量抠出来单独比对。
    tree = ast.parse(inspect.getsource(pp))
    fallback = None
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        targets = [t for t in node.targets if isinstance(t, ast.Name)]
        if not any(t.id == "_D_NO_FLY_ZONES" for t in targets):
            continue
        call = node.value
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "frozenset":
            fallback = frozenset(ast.literal_eval(call.args[0]))
    assert fallback is not None, "未找到 path_planner 中的兜底禁飞区字面量"
    assert fallback == ui.NO_FLY_ZONE_SET
