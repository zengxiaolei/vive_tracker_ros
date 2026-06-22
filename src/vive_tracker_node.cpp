#include <stdio.h>
#include <string.h>
#include <survive_api.h>
#include <os_generic.h>

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <string>
#include <map>

static volatile int keepRunning = 1;

#ifdef __linux__
#include <assert.h>
#include <signal.h>
#include <stdlib.h>

void intHandler(int dummy)
{
	if (keepRunning == 0)
		exit(-1);
	keepRunning = 0;
}
#endif

static void log_fn(SurviveSimpleContext *actx, SurviveLogLevel logLevel, const char *msg)
{
	fprintf(stderr, "(%f) SimpleApi: %s\n", survive_simple_run_time(actx), msg);
}

std::map<const SurviveSimpleObject *, ros::Publisher> pub_map;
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
	ros::init(argc, argv, "vive_tracker_pose_node");
	ros::NodeHandle nh;

#ifdef __linux__
	signal(SIGINT, intHandler);
	signal(SIGTERM, intHandler);
	signal(SIGKILL, intHandler);
#endif

	SurviveSimpleContext *actx = survive_simple_init_with_logger(argc, argv, log_fn);
	if (actx == 0)
		return 0;

	double start_time = OGGetAbsoluteTime();
	survive_simple_start_thread(actx);

	for (const SurviveSimpleObject *it = survive_simple_get_first_object(actx); it != 0;
		 it = survive_simple_get_next_object(actx, it))
	{
		printf("Found Device: %s\n", survive_simple_object_name(it));
	}

	struct SurviveSimpleEvent event = {};
	while (keepRunning && survive_simple_wait_for_event(actx, &event) != SurviveSimpleEventType_Shutdown)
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
			{
				break;
			}

			if (strstr(raw_sn, "LHB") == raw_sn)
			{
				break;
			}

			std::string safe_sn = sanitizeTopicName(raw_sn);
			std::string topic = "/vive_tracker/pose_" + safe_sn;

			if (pub_map.find(pose_event->object) == pub_map.end())
			{
				pub_map[pose_event->object] = nh.advertise<geometry_msgs::PoseStamped>(topic, 10);
				printf("Create Topic: %s  Raw SN: %s\n", topic.c_str(), raw_sn);
			}

			SurvivePose pose = pose_event->pose;
			FLT timecode = pose_event->time;
			printf("%s %s %f: %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f\n",
				   survive_simple_object_name(pose_event->object),
				   raw_sn,
				   timecode,
				   pose.Pos[0], pose.Pos[1], pose.Pos[2],
				   pose.Rot[0], pose.Rot[1], pose.Rot[2], pose.Rot[3]);

			geometry_msgs::PoseStamped ros_pose;
			ros_pose.header.stamp = ros::Time(pose_event->time);
			ros_pose.header.frame_id = frame_id;

			ros_pose.pose.position.x = pose.Pos[0];
			ros_pose.pose.position.y = pose.Pos[1];
			ros_pose.pose.position.z = pose.Pos[2];

			ros_pose.pose.orientation.w = pose.Rot[0];
			ros_pose.pose.orientation.x = pose.Rot[1];
			ros_pose.pose.orientation.y = pose.Rot[2];
			ros_pose.pose.orientation.z = pose.Rot[3];

			pub_map[pose_event->object].publish(ros_pose);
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
		}
		ros::spinOnce();
	}

	printf("Cleaning up\n");
	survive_simple_close(actx);
	return 0;
}