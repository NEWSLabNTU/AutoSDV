import os

from autosdv_waypoint_follower.record import keep_slot, missing_path_file


def test_keep_slot_thins_a_15hz_stream_to_10hz():
    last, kept = None, 0
    for i in range(150):                       # 10 s of 15 Hz arrivals
        keep, slot = keep_slot(i / 15.0, 0.1, last)
        if keep:
            kept += 1
            last = slot
    assert 95 <= kept <= 100


def test_a_survey_only_route_has_no_path_file(tmp_path):
    (tmp_path / 'route.yaml').write_text('markers: []\n')
    assert missing_path_file(str(tmp_path)) == 'path.csv'
    (tmp_path / 'path.csv').write_text('0,0\n')
    assert missing_path_file(str(tmp_path)) is None


def test_a_bag_recorded_before_the_rename_keeps_its_label():
    from autosdv_waypoint_follower import bag_meta as bm
    old = {'schema': 1, 'course_name': 'hall_demo', 'course_hash': 'ab' * 32,
           'route_hash': 'cd' * 32, 'route_kind': None}
    assert bm.route_name(old) == 'hall_demo'
    assert bm.route_label(old) == 'hall_demo'
    assert bm.route_from_meta({'course_name': 'uturn'}) == 'uturn'
    new = {'dir_name': 'my_hall', 'route_name': 'uturn'}
    assert bm.route_name(new) == 'uturn' and bm.route_label(new) == 'my_hall'
