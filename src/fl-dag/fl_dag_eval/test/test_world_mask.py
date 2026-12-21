from pathlib import Path

from fl_dag_eval.world_mask import build_world_mask


SIMPLE_WORLD = '''
<sdf version="1.6">
  <model name="bounded_room">
    <link name="walls">
      <collision name="left">
        <pose>0 2 0 0 0 0</pose>
        <geometry><box><size>0.5 4.5 1</size></box></geometry>
      </collision>
      <collision name="right">
        <pose>4 2 0 0 0 0</pose>
        <geometry><box><size>0.5 4.5 1</size></box></geometry>
      </collision>
      <collision name="bottom">
        <pose>2 0 0 0 0 0</pose>
        <geometry><box><size>4.5 0.5 1</size></box></geometry>
      </collision>
      <collision name="top">
        <pose>2 4 0 0 0 0</pose>
        <geometry><box><size>4.5 0.5 1</size></box></geometry>
      </collision>
    </link>
  </model>
</sdf>
'''


def test_world_mask_flood_fill_stays_inside_collision_walls(tmp_path: Path):
    sdf_path = tmp_path / 'model.sdf'
    sdf_path.write_text(SIMPLE_WORLD, encoding='utf-8')

    mask = build_world_mask(
        sdf_path,
        seed_points=[(1.0, 1.0)],
        resolution=0.25,
        inflation=0.0,
    )

    inside = mask.index(2.0, 2.0)
    wall_or_outside = mask.index(-0.1, 2.0)
    assert inside in mask.reachable
    assert wall_or_outside not in mask.reachable
    assert mask.index(10.0, 10.0) is None
