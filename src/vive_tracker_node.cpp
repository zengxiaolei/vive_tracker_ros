#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <signal.h>
#include <cstdlib>
#include <cassert>
#include <chrono>

#include <survive_api.h>
#include <os_generic.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

static volatile int keepRunning = 1;

void intHandler(int dummy)
{
    (void)dummy;
    if (keepRunning == 0)
        std::exit(-1);
    keepRunning = 0;
}

static void log_fn(SurviveSimpleContext *actx, SurviveLogLevel logLevel, const char *msg)
{
    (void)logLevel;
    fprintf(stderr, "(%f) SimpleApi: %s\n", survive_simple_run_time(actx), msg);
}

std::map<const SurviveSimpleObject *, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> pub_map;
const std::string frame_id = "world";

std::string sanitizeTopicName(const char *raw)
{
    if (!raw)
        return "";
    std::string s(raw);
    for (char &c : s)
    {
        if (c == '-')
            c = '_';
    }
    return s;
}

int main(int argc, char **argv)
{

    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("vive_tracker_pose_node");
    auto clock = node->get_clock();
    RCLCPP_INFO(node->get_logger(), "Vive Tracker ROS2 Node Start");

    signal(SIGINT, intHandler);
    signal(SIGTERM, intHandler);

    SurviveSimpleContext *actx = survive_simple_init_with_logger(argc, argv, log_fn);
    if (!actx)
    {
        RCLCPP_ERROR(node->get_logger(), "survive_simple_init failed!");
        rclcpp::shutdown();
        return -1;
    }

    double start_time = OGGetAbsoluteTime();
    survive_simple_start_thread(actx);

    for (const SurviveSimpleObject *it = survive_simple_get_first_object(actx); it != nullptr;
         it = survive_simple_get_next_object(actx, it))
    {
        printf("Found Device: %s\n", survive_simple_object_name(it));
    }

    struct SurviveSimpleEvent event = {};
    while (keepRunning && rclcpp::ok() && survive_simple_wait_for_event(actx, &event) != SurviveSimpleEventType_Shutdown)
    {
        switch (event.event_type)
        {
        case SurviveSimpleEventType_PoseUpdateEvent:
        {
            const struct SurviveSimplePoseUpdatedEvent *pose_event = survive_simple_get_pose_updated_event(&event);
            if (!pose_event || !pose_event->object)
                break;

            const char *raw_sn = survive_simple_serial_number(pose_event->object);
            if (!raw_sn || strlen(raw_sn) == 0)
                break;

            if (strstr(raw_sn, "LHB") == raw_sn)
                break;

            std::string safe_sn = sanitizeTopicName(raw_sn);
            std::string topic = "/vive_tracker/pose_" + safe_sn;

            if (pub_map.find(pose_event->object) == pub_map.end())
            {
                auto pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(topic, 10);
                pub_map[pose_event->object] = pub;
                printf("Create Topic: %s  Raw SN: %s\n", topic.c_str(), raw_sn);
            }

            SurvivePose pose = pose_event->pose;
            FLT timecode = pose_event->time;
            printf("%s %s %f: %8.5f %8.5f %8.5f %8.5f %8.5f %8.5f %8.5f\n",
                   survive_simple_object_name(pose_event->object),
                   raw_sn,
                   timecode,
                   pose.Pos[0], pose.Pos[1], pose.Pos[2],
                   pose.Rot[0], pose.Rot[1], pose.Rot[2], pose.Rot[3]);

            geometry_msgs::msg::PoseStamped ros_pose;
            ros_pose.header.stamp = clock->now();
            ros_pose.header.frame_id = frame_id;

            ros_pose.pose.position.x = pose.Pos[0];
            ros_pose.pose.position.y = pose.Pos[1];
            ros_pose.pose.position.z = pose.Pos[2];

            ros_pose.pose.orientation.w = pose.Rot[0];
            ros_pose.pose.orientation.x = pose.Rot[1];
            ros_pose.pose.orientation.y = pose.Rot[2];
            ros_pose.pose.orientation.z = pose.Rot[3];

            pub_map[pose_event->object]->publish(ros_pose);
            break;
        }
        case SurviveSimpleEventType_ButtonEvent:
        {
            const struct SurviveSimpleButtonEvent *button_event = survive_simple_get_button_event(&event);
            SurviveObjectSubtype subtype = survive_simple_object_get_subtype(button_event->object);
            printf("%s input %s (%d) ", survive_simple_object_name(button_event->object),
                   SurviveInputEventStr(button_event->event_type), button_event->event_type);

            FLT v1 = survive_simple_object_get_input_axis(button_event->object, SURVIVE_AXIS_TRACKPAD_X) / 2. + .5;

            if (button_event->button_id != 255)
            {
                printf(" button %16s (%2d) ", SurviveButtonsStr(subtype, button_event->button_id),
                       button_event->button_id);

                if (button_event->button_id == SURVIVE_BUTTON_SYSTEM)
                {
                    FLT v = 1 - survive_simple_object_get_input_axis(button_event->object, SURVIVE_AXIS_TRIGGER);
                    survive_simple_object_haptic(button_event->object, 30, v, .5);
                }
            }
            for (int i = 0; i < button_event->axis_count; i++)
            {
                printf(" %20s (%2d) %+5.4f   ", SurviveAxisStr(subtype, button_event->axis_ids[i]),
                       button_event->axis_ids[i], button_event->axis_val[i]);
            }
            printf("\n");
            break;
        }
        case SurviveSimpleEventType_ConfigEvent:
        {
            const struct SurviveSimpleConfigEvent *cfg_event = survive_simple_get_config_event(&event);
            printf("(%f) %s received configuration of length %u type %d-%d\n", cfg_event->time,
                   survive_simple_object_name(cfg_event->object), (unsigned)strlen(cfg_event->cfg),
                   survive_simple_object_get_type(cfg_event->object),
                   survive_simple_object_get_subtype(cfg_event->object));
            break;
        }
        case SurviveSimpleEventType_DeviceAdded:
        case SurviveSimpleEventType_None:
            break;
        default:
            break;
        }

        rclcpp::spin_some(node);
        rclcpp::sleep_for(std::chrono::milliseconds(10));
    }

    printf("Cleaning up survive api\n");
    survive_simple_close(actx);
    RCLCPP_INFO(node->get_logger(), "Node exit");
    rclcpp::shutdown();
    return 0;
}