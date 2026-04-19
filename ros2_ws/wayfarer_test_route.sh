#!/bin/bash

ros2 action send_goal /valhalla/compute_route ros2_valhalla_msg/action/ComputeRoute "
{
  request_id: 'route_123',
  start: {
    header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'},
    point: {lat: 47.058275, lon: 15.455773}
  },
  goal: {
    header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'},
    point: {lat: 47.07307775351743, lon: 15.41746730940318}
  },
  search_radius: 100.0,
  avoid_highways: true,
  avoid_tolls: false,
  avoid_ferries: true
}"