from analyze_matched_provisional import poses, timeline, F


def test_pose_defaults_and_timestamp_reset(tmp_path):
    p=tmp_path/"pose.log"
    p.write_text('''header {
 stamp { sec: 2 }
}
header {
 sec: 3
 nsec: 500000000
}
pose {
 name: "camera_link"
 orientation {
  w: 1
 }
}
header {
 sec: 4
}
pose {
 name: "camera_link"
 orientation {
  z: 0.7071067811865475
  w: 0.7071067811865475
 }
}
''')
    samples=poses(p)
    assert samples[0] == (3.5,0.)
    assert samples[1][0] == 4.
    assert abs(samples[1][1]-1.57079632679)<1e-9


def test_final_sustained_return_is_separate_from_pre_exit_accept():
    def row(i,t,visible,accepted=False):
        return dict(event_index=i,stamp_ns=round(t*1e9),source_time=t,kind="camera",stage=F,
                    visibility_proxy=visible,detection_A="yes",fresh_A=1,clean_crop=True,
                    ambiguous_crop=False,strong=True,pending_after=(None,0,0),trusted=accepted,provisional=False)
    rows=[row(1,162.,True,True),row(2,163.,True),row(3,170.,False),
          row(4,179.,True),row(5,180.,True),row(6,181.,True,True)]
    result=timeline(rows,F)
    assert result["milestones"]["visible"]["event_index"]==4
    assert result["milestones"]["trusted"]["event_index"]==6
    assert result["delays_to_trusted_s"]["visible"]==2.


def test_shadow_records_eligible_bbox_without_camera_side_effect():
    from types import SimpleNamespace
    from provisional_modes import route

    output=SimpleNamespace(bbox=(1,2,30,80),raw_id="1",provisional=True)
    record,camera=route("SHADOW",output)
    assert record is output and record.bbox==(1,2,30,80)
    assert camera is None
    assert route("OFF",output)==(None,None)
    assert route("ON",output)==(output,output)
    native=SimpleNamespace(bbox=(1,2,30,80),raw_id="1",provisional=False)
    assert route("SHADOW",native)==(None,native)
