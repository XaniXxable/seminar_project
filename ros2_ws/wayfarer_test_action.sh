#! /bin/bash

ros2 action send_goal /valhalla/compute_trace_attributes ros2_valhalla_msg/action/ComputeTraceAttributes "
{
  request_id: 'test_request',
  costing: {costing_option: 3},
  shape_match: {shape_match_option: 2},
  search_radius: 6,
  shape: [
    {
      fix: {
        header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'},
        point: {lat: 47.058275, lon: 15.455773}
      },
      accuracy_m: 1.0,
      covariance: {cov: [1.0, 0.0, 0.0, 1.0], frame: 'map'},
      source_topic: 'topic_name',
      source_seq: 0
    },
    {
      fix: {
        header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'},
        point: {lat: 47.058280, lon: 15.455780}
      },
      accuracy_m: 1.0,
      covariance: {cov: [1.0, 0.0, 0.0, 1.0], frame: 'map'},
      source_topic: 'topic_name',
      source_seq: 1
    }
  ],
  edge_filters: {
    attributes: 1786145685494,
    action: {include: true}
  }
}"
