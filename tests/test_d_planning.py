# -*- coding: utf-8 -*-
"""D 题规划算法测试：蛇形遍历 + A* 引导。

A* 的正确性在这里用「可判定性质」表达，而不是写死某条路径的坐标——
写死坐标的测试在换场地时会一起失效，等于没测。
"""
import pytest

import path_planner as pp
import uav_interfaces as ui


def _manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# ---------------------------------------------------------------------------
# 蛇形搜索路径
# ---------------------------------------------------------------------------
@pytest.fixture(scope="module")
def d_route():
    return pp.plan_serpentine_route_d()


def test_d_route_covers_all_80_cells(d_route):
    cells = [wp[3] for wp in d_route]
    assert len(cells) == 80
    assert len(set(cells)) == 80
    ok, problems = pp.validate_serpentine_route_d(d_route)
    assert ok, problems


def test_d_route_stays_inside_field(d_route):
    for x, y, _z, cell in d_route:
        assert 0 <= x and x + pp.D_CELL_SIZE_DM <= ui.D_FIELD_WIDTH_DM, cell
        assert 0 <= y and y + pp.D_CELL_SIZE_DM <= ui.D_FIELD_DEPTH_DM, cell


def test_d_route_holds_flight_height(d_route):
    for _x, _y, z, _cell in d_route:
        assert z == pp.D_FLIGHT_HEIGHT_DM


def test_d_route_is_snake(d_route):
    """偶数列 Y 递增、奇数列 Y 递减，且相邻点间距恒为一格。"""
    for gx in range(pp.D_GRID_COLS):
        ys = [wp[1] for wp in d_route if wp[3].startswith("X{}Y".format(gx))]
        expected = [gy * pp.D_CELL_SIZE_DM for gy in range(pp.D_GRID_ROWS)]
        assert ys == (expected if gx % 2 == 0 else expected[::-1])
    for prev, cur in zip(d_route, d_route[1:]):
        assert abs(cur[0] - prev[0]) + abs(cur[1] - prev[1]) == pp.D_CELL_SIZE_DM


# ---------------------------------------------------------------------------
# A*
# ---------------------------------------------------------------------------
def _assert_valid_path(path, start, goal, no_fly):
    assert path, "期望有路径，实际返回空列表"
    assert path[0] == start
    assert path[-1] == goal
    for cell in path:
        assert 0 <= cell[0] < pp.D_GRID_COLS
        assert 0 <= cell[1] < pp.D_GRID_ROWS
        assert cell not in no_fly, "路径穿过禁飞区: {}".format(cell)
    for a, b in zip(path, path[1:]):
        assert _manhattan(a, b) == 1, "非法的非相邻跳步 {} -> {}".format(a, b)
    assert len(set(path)) == len(path), "路径出现重复格"


@pytest.mark.parametrize(
    "start,goal",
    [
        ((0, 0), (9, 7)),
        ((9, 0), (0, 7)),
        ((4, 6), (1, 0)),
        ((0, 7), (9, 7)),
        ((7, 3), (6, 4)),
    ],
)
def test_a_star_returns_valid_avoiding_path(start, goal):
    assert start not in ui.NO_FLY_ZONE_SET
    assert goal not in ui.NO_FLY_ZONE_SET
    path = pp.plan_a_star_route(start, goal, avoid_no_fly=True)
    _assert_valid_path(path, start, goal, ui.NO_FLY_ZONE_SET)


def test_a_star_ignores_no_fly_when_disabled():
    """关闭避让后应能直线走格子，且不再受禁飞区约束。"""
    start, goal = (0, 0), (9, 7)
    path = pp.plan_a_star_route(start, goal, avoid_no_fly=False)
    assert path[0] == start and path[-1] == goal
    assert len(path) - 1 == _manhattan(start, goal), "无障碍时应为曼哈顿最短"
    assert any(cell in ui.NO_FLY_ZONE_SET for cell in path), "该场景本应穿过禁飞区"


def test_a_star_rejects_endpoints_in_no_fly_zone():
    """起止点在禁飞区属调用方错误，应返回空列表而不是抛异常。"""
    blocked = sorted(ui.NO_FLY_ZONE_SET)[0]
    assert pp.plan_a_star_route(blocked, (9, 7)) == []
    assert pp.plan_a_star_route((0, 0), blocked) == []


def test_a_star_same_start_and_goal():
    assert pp.plan_a_star_route((3, 3), (3, 3)) == [(3, 3)]


def test_a_star_is_not_longer_than_detour_bound():
    """避开禁飞区的路径长度应落在 [曼哈顿距离, 全格数] 之间。"""
    start, goal = (0, 0), (9, 7)
    path = pp.plan_a_star_route(start, goal, avoid_no_fly=True)
    assert _manhattan(start, goal) <= len(path) - 1 < pp.D_GRID_COLS * pp.D_GRID_ROWS


# ---------------------------------------------------------------------------
# 最远目标选择
# ---------------------------------------------------------------------------
def test_select_farthest_target_picks_longest_path():
    exit_cell = (9, 7)
    targets = [(0, 0, "red"), (2, 2, "green"), (8, 6, "blue")]
    best, path = pp.select_farthest_target(targets, exit_cell)
    assert best is not None
    assert path and path[-1] == exit_cell

    lengths = [
        len(pp.plan_a_star_route((t[0], t[1]), exit_cell, avoid_no_fly=True))
        for t in targets
    ]
    assert len(path) == max(lengths)
    assert best in targets


def test_select_farthest_target_returns_none_for_unreachable():
    """目标落在禁飞区 → 无路径 → 返回 (None, [])。"""
    blocked = (sorted(ui.NO_FLY_ZONE_SET)[0][0], sorted(ui.NO_FLY_ZONE_SET)[0][1])
    best, path = pp.select_farthest_target([(blocked[0], blocked[1], "red")], (9, 7))
    assert best is None
    assert path == []
