"""Configuration regressions for the isolated pothole obstacle layer."""

from pathlib import Path

import pytest
import yaml


def _repo_root():
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'nav2/src/nav2/config/nav2_real_params.yaml'
        if candidate.is_file():
            return parent
    raise AssertionError('repository root not found')


@pytest.fixture(scope='module')
def costmaps():
    config_path = _repo_root() / 'nav2/src/nav2/config/nav2_real_params.yaml'
    with config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    return {
        'local': config['local_costmap']['local_costmap']['ros__parameters'],
        'global': config['global_costmap']['global_costmap'][
            'ros__parameters'],
    }


@pytest.mark.parametrize('name', ['local', 'global'])
def test_pothole_layer_is_between_obstacle_and_inflation(costmaps, name):
    params = costmaps[name]
    assert params['plugins'].index('pothole_layer') == (
        params['plugins'].index('obstacle_layer') + 1)
    assert params['plugins'].index('inflation_layer') > (
        params['plugins'].index('pothole_layer'))


@pytest.mark.parametrize('name', ['local', 'global'])
def test_pothole_layer_uses_independent_max_combined_pointcloud_sources(
        costmaps, name):
    params = costmaps[name]
    layer = params['pothole_layer']
    assert layer['plugin'] == 'nav2_costmap_2d::ObstacleLayer'
    assert layer['enabled'] is False
    assert layer['clear_on_toggle'] is True
    assert layer['preserve_unknown_on_free'] is True
    assert layer['footprint_clearing_enabled'] is False
    assert layer['dirty_bounds_padding'] > 0.0
    assert layer['combination_method'] == 1
    assert layer['observation_sources'].split() == [
        'pothole_marking', 'pothole_clearing']
    assert layer['min_obstacle_height'] == pytest.approx(0.0)
    assert layer['max_obstacle_height'] == pytest.approx(0.5)

    marking = layer['pothole_marking']
    assert marking['topic'] == '/pothole_nav/marking'
    assert marking['data_type'] == 'PointCloud2'
    assert marking['marking'] is True
    assert marking['clearing'] is False
    assert marking['obstacle_min_range'] == pytest.approx(0.0)
    assert marking['obstacle_max_range'] == pytest.approx(2.0)
    assert 'raytrace_min_range' not in marking
    assert 'raytrace_max_range' not in marking

    clearing = layer['pothole_clearing']
    assert clearing['topic'] == '/pothole_nav/clearing'
    assert clearing['data_type'] == 'PointCloud2'
    assert clearing['marking'] is False
    assert clearing['clearing'] is True
    assert clearing['raytrace_min_range'] == pytest.approx(0.0)
    assert clearing['raytrace_max_range'] == pytest.approx(2.0)
    assert 'obstacle_min_range' not in clearing
    assert 'obstacle_max_range' not in clearing

    for source in (marking, clearing):
        assert source['observation_persistence'] == pytest.approx(0.0)
        assert source['expected_update_rate'] == pytest.approx(0.0)
        assert source['min_obstacle_height'] == pytest.approx(0.0)
        assert source['max_obstacle_height'] == pytest.approx(0.5)


def test_global_pothole_costmap_tracks_unknown_space(costmaps):
    assert costmaps['global']['track_unknown_space'] is True
