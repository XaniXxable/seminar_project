#include <string>
#include "ros2_valhalla_msg/msg/road_class.hpp"
#include "ros2_valhalla_msg/msg/travers.hpp"
#include "ros2_valhalla_msg/msg/use.hpp"
#include "ros2_valhalla_msg/msg/surface.hpp"
#include "ros2_valhalla_msg/msg/attributes.hpp"

namespace valhalla_wayfarer
{
    std::string road_class_to_string(uint8_t road_class)
    {
        switch (road_class)
        {
        case ros2_valhalla_msg::msg::RoadClass::MOTORWAY:
            return "motorway";
        case ros2_valhalla_msg::msg::RoadClass::TRUNK:
            return "trunk";
        case ros2_valhalla_msg::msg::RoadClass::PRIMARY:
            return "primary";
        case ros2_valhalla_msg::msg::RoadClass::SECONDARY:
            return "secondary";
        case ros2_valhalla_msg::msg::RoadClass::TERTIARY:
            return "tertiary";
        case ros2_valhalla_msg::msg::RoadClass::UNCLASSIFIED:
            return "unclassified";
        case ros2_valhalla_msg::msg::RoadClass::RESIDENTIAL:
            return "residential";
        case ros2_valhalla_msg::msg::RoadClass::SERVICE_OTHER:
            return "service_other";
        default:
            return "unknown";
        }
    }

    ros2_valhalla_msg::msg::RoadClass string_to_road_class(const std::string &roadClassStr)
    {
        ros2_valhalla_msg::msg::RoadClass roadClass;
        if (roadClassStr == "motorway")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::MOTORWAY;
        else if (roadClassStr == "trunk")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::TRUNK;
        else if (roadClassStr == "primary")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::PRIMARY;
        else if (roadClassStr == "secondary")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::SECONDARY;
        else if (roadClassStr == "tertiary")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::TERTIARY;
        else if (roadClassStr == "unclassified")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::UNCLASSIFIED;
        else if (roadClassStr == "residential")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::RESIDENTIAL;
        else if (roadClassStr == "service_other")
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::SERVICE_OTHER;
        else
            roadClass.road_class = ros2_valhalla_msg::msg::RoadClass::UNCLASSIFIED;
        return roadClass;
    }

    std::string travers_to_string(uint8_t traversability)
    {
        switch (traversability)
        {
        case ros2_valhalla_msg::msg::Travers::FORWARD:
            return "forward";
        case ros2_valhalla_msg::msg::Travers::BACKWARD:
            return "backward";
        case ros2_valhalla_msg::msg::Travers::BOTH:
            return "both";
        default:
            return "unknown";
        }
    }

    ros2_valhalla_msg::msg::Travers string_to_travers(std::string traversability)
    {
        ros2_valhalla_msg::msg::Travers travers;

        if (traversability == "forward")
        {
            travers.traversability = ros2_valhalla_msg::msg::Travers::FORWARD;
        }
        else if (traversability == "backward")
        {
            travers.traversability = ros2_valhalla_msg::msg::Travers::BACKWARD;
        }
        else if (traversability == "both")
        {
            travers.traversability = ros2_valhalla_msg::msg::Travers::BOTH;
        }
        else
        {
            throw std::invalid_argument("Unknown traversability");
        }

        return travers;
    }

    std::string use_to_string(uint8_t use)
    {
        switch (use)
        {
        case ros2_valhalla_msg::msg::Use::ROAD:
            return "road";
        case ros2_valhalla_msg::msg::Use::RAMP:
            return "ramp";
        case ros2_valhalla_msg::msg::Use::CYCLEWAY:
            return "cycleway";
        case ros2_valhalla_msg::msg::Use::FOOTWAY:
            return "footway";
        case ros2_valhalla_msg::msg::Use::STEPS:
            return "steps";
        default:
            return "unknown";
        }
    }

    ros2_valhalla_msg::msg::Use string_to_use(std::string use_str)
    {
        ros2_valhalla_msg::msg::Use use;

        if (use_str == "road")
        {
            use.use = ros2_valhalla_msg::msg::Use::ROAD;
        }
        else if (use_str == "ramp")
        {
            use.use = ros2_valhalla_msg::msg::Use::RAMP;
        }
        else if (use_str == "cycleway")
        {
            use.use = ros2_valhalla_msg::msg::Use::CYCLEWAY;
        }
        else if (use_str == "footway")
        {
            use.use = ros2_valhalla_msg::msg::Use::FOOTWAY;
        }
        else if (use_str == "steps")
        {
            use.use = ros2_valhalla_msg::msg::Use::STEPS;
        }
        else
        {
            throw std::invalid_argument("Unknown use");
        }

        return use;
    }

    std::string surface_to_string(uint8_t surface)
    {
        switch (surface)
        {
        case ros2_valhalla_msg::msg::Surface::PAVED_SMOOTH:
            return "paved_smooth";
        case ros2_valhalla_msg::msg::Surface::PAVED:
            return "paved";
        case ros2_valhalla_msg::msg::Surface::GRAVEL:
            return "gravel";
        case ros2_valhalla_msg::msg::Surface::DIRT:
            return "dirt";
        default:
            return "unknown";
        }
    }

    ros2_valhalla_msg::msg::Surface string_to_surface(std::string surface_str)
    {
        ros2_valhalla_msg::msg::Surface surface;

        if (surface_str == "paved_smooth")
        {
            surface.surface = ros2_valhalla_msg::msg::Surface::PAVED_SMOOTH;
        }
        else if (surface_str == "paved")
        {
            surface.surface = ros2_valhalla_msg::msg::Surface::PAVED;
        }
        else if (surface_str == "gravel")
        {
            surface.surface = ros2_valhalla_msg::msg::Surface::GRAVEL;
        }
        else if (surface_str == "dirt")
        {
            surface.surface = ros2_valhalla_msg::msg::Surface::DIRT;
        }
        else
        {
            throw std::invalid_argument("Unknown surface type");
        }

        return surface;
    }

    std::vector<std::string> bitmask_to_attribute_list(uint64_t bitmask)
    {
        std::vector<std::string> attributes;
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_NAMES)
            attributes.push_back("edge.names");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_LENGTH)
            attributes.push_back("edge.length");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SPEED)
            attributes.push_back("edge.speed");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SPEED_LIMIT)
            attributes.push_back("edge.speed_limit");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_ROAD_CLASS)
            attributes.push_back("edge.road_class");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRAVERSABILITY)
            attributes.push_back("edge.traversability");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_USE)
            attributes.push_back("edge.use");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TOLL)
            attributes.push_back("edge.toll");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_UNPAVED)
            attributes.push_back("edge.unpaved");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TUNNEL)
            attributes.push_back("edge.tunnel");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_BRIDGE)
            attributes.push_back("edge.bridge");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_ROUNDABOUT)
            attributes.push_back("edge.roundabout");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_DRIVE_ON_RIGHT)
            attributes.push_back("edge.drive_on_right");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SURFACE)
            attributes.push_back("edge.surface");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SIGN_EXIT_NUMBER)
            attributes.push_back("edge.sign.exit_number");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SIGN_EXIT_BRANCH)
            attributes.push_back("edge.sign.exit_branch");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SIGN_EXIT_TOWARD)
            attributes.push_back("edge.sign.exit_toward");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SIGN_EXIT_NAME)
            attributes.push_back("edge.sign.exit_name");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRAVEL_MODE)
            attributes.push_back("edge.travel_mode");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_VEHICLE_TYPE)
            attributes.push_back("edge.vehicle_type");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_PEDESTRIAN_TYPE)
            attributes.push_back("edge.pedestrian_type");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_BICYCLE_TYPE)
            attributes.push_back("edge.bicycle_type");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRANSIT_TYPE)
            attributes.push_back("edge.transit_type");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_ID)
            attributes.push_back("edge.id");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_INDOOR)
            attributes.push_back("edge.indoor");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_WAY_ID)
            attributes.push_back("edge.way_id");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_WEIGHTED_GRADE)
            attributes.push_back("edge.weighted_grade");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_MAX_UPWARD_GRADE)
            attributes.push_back("edge.max_upward_grade");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_MAX_DOWNWARD_GRADE)
            attributes.push_back("edge.max_downward_grade");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_MEAN_ELEVATION)
            attributes.push_back("edge.mean_elevation");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_LANE_COUNT)
            attributes.push_back("edge.lane_count");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_CYCLE_LANE)
            attributes.push_back("edge.cycle_lane");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_BICYCLE_NETWORK)
            attributes.push_back("edge.bicycle_network");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SAC_SCALE)
            attributes.push_back("edge.sac_scale");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SHOULDER)
            attributes.push_back("edge.shoulder");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_SIDEWALK)
            attributes.push_back("edge.sidewalk");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_DENSITY)
            attributes.push_back("edge.density");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRUCK_SPEED)
            attributes.push_back("edge.truck_speed");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRUCK_ROUTE)
            attributes.push_back("edge.truck_route");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_COUNTRY_CROSSING)
            attributes.push_back("edge.country_crossing");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_FORWARD)
            attributes.push_back("edge.forward");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_TRAFFIC_SIGNAL)
            attributes.push_back("edge.traffic_signal");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_HOV_TYPE)
            attributes.push_back("edge.hov_type");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_BEGIN_OSM_NODE_ID)
            attributes.push_back("edge.begin_osm_node_id");
        if (bitmask & ros2_valhalla_msg::msg::Attributes::EDGE_END_OSM_NODE_ID)
            attributes.push_back("edge.end_osm_node_id");

        attributes.push_back("matched.point");
        attributes.push_back("node.intersecting_edge.begin_heading");
        attributes.push_back("node.intersecting_edge.from_edge_name_consistency");
        attributes.push_back("node.intersecting_edge.to_edge_name_consistency");

        return attributes;
    }

    std::string shape_match_option_to_string(uint8_t shape_match_option)
    {
        switch (shape_match_option)
        {
        case ros2_valhalla_msg::msg::ShapeMatchOptions::WALK:
            return "walk";
        case ros2_valhalla_msg::msg::ShapeMatchOptions::DRIVE:
            return "drive";
        case ros2_valhalla_msg::msg::ShapeMatchOptions::MAP_SNAP:
            return "map_snap";
        default:
            return "unknown";
        }
    }

    std::string costing_option_to_string(uint8_t costing_option)
    {
        switch (costing_option)
        {
        case ros2_valhalla_msg::msg::CostingOptions::AUTO:
            return "auto";
        case ros2_valhalla_msg::msg::CostingOptions::AUTO_SHORTER:
            return "auto_shorter";
        case ros2_valhalla_msg::msg::CostingOptions::BICYCLE:
            return "bicycle";
        case ros2_valhalla_msg::msg::CostingOptions::PEDESTRIAN:
            return "pedestrian";
        case ros2_valhalla_msg::msg::CostingOptions::MOTORCYCLE:
            return "motorcycle";
        case ros2_valhalla_msg::msg::CostingOptions::TRUCK:
            return "truck";
        case ros2_valhalla_msg::msg::CostingOptions::BUS:
            return "bus";
        case ros2_valhalla_msg::msg::CostingOptions::TAXI:
            return "taxi";
        case ros2_valhalla_msg::msg::CostingOptions::MOTOR_SCOOTER:
            return "motor_scooter";
        case ros2_valhalla_msg::msg::CostingOptions::TRANSIT:
            return "transit";
        default:
            return "unknown";
        }
    }

} // namespace valhalla_wayfarer