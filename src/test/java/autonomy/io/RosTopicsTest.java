package autonomy.io;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ArrayNode;
import com.fasterxml.jackson.databind.node.ObjectNode;
import com.javiergs.turtle4j.RobotCapabilities;
import org.junit.jupiter.api.Test;

/**
 * Tests that {@link RosRobotIO.Topics#resolve} picks the right topics from turtle4j discovery, using
 * the topic lists of the real TurtleBot 4 and of the Turtlesim Docker simulator.
 */
class RosTopicsTest {

    private static final ObjectMapper JSON = new ObjectMapper();

    /**
     * Builds a turtle4j discovery snapshot from name and type pairs, in the rosapi response format.
     *
     * @param pairs alternating topic names and types
     * @return the snapshot
     */
    private static RobotCapabilities discovered(String... pairs) {
        ObjectNode topics = JSON.createObjectNode();
        ArrayNode names = topics.putArray("topics");
        ArrayNode types = topics.putArray("types");
        for (int i = 0; i < pairs.length; i += 2) {
            names.add(pairs[i]);
            types.add(pairs[i + 1]);
        }
        ObjectNode services = JSON.createObjectNode();
        services.putArray("services");
        return RobotCapabilities.fromDiscovery(topics, services);
    }

    /**
     * Topics captured from the TurtleBot 4 Standard on 2026-12-17.
     *
     * @return its discovery snapshot
     */
    private static RobotCapabilities turtlebot4() {
        return discovered(
                "/scan", "sensor_msgs/msg/LaserScan",
                "/odom", "nav_msgs/msg/Odometry",
                "/imu", "sensor_msgs/msg/Imu",
                "/battery_state", "sensor_msgs/msg/BatteryState",
                "/cmd_vel", "geometry_msgs/msg/TwistStamped",
                "/cmd_vel_unstamped", "geometry_msgs/msg/Twist",
                "/oakd/rgb/preview/image_raw", "sensor_msgs/msg/Image",
                "/tf", "tf2_msgs/msg/TFMessage");
    }

    /**
     * Topics published by the Turtlesim Docker simulator.
     *
     * @return its discovery snapshot
     */
    private static RobotCapabilities turtlesim() {
        return discovered(
                "/turtle1/cmd_vel", "geometry_msgs/msg/Twist",
                "/turtle1/pose", "turtlesim/msg/Pose",
                "/turtle1/color_sensor", "turtlesim/msg/Color",
                "/rosout", "rcl_interfaces/msg/Log");
    }

    /**
     * On the TurtleBot 4, velocity goes to {@code /cmd_vel_unstamped}, never the stamped
     * {@code /cmd_vel}, even though turtle4j does not recognize it as a velocity topic.
     */
    @Test
    void turtlebot4Topics() {
        RobotCapabilities caps = turtlebot4();
        assertEquals(RobotCapabilities.DiscoveryStatus.COMPLETE, caps.getDiscoveryStatus());
        RosRobotIO.Topics t = RosRobotIO.Topics.resolve(caps, null, null);
        assertEquals("/scan", t.scan());
        assertEquals("/odom", t.odom());
        assertEquals(RosRobotIO.ODOMETRY, t.odomType());
        assertEquals("/cmd_vel_unstamped", t.cmd());
        assertTrue(t.summary().contains("lidar /scan (discovered)"), t.summary());
    }

    /**
     * On Turtlesim, velocity and pose come from the turtle's topics, and the missing lidar falls back
     * to {@code /scan}.
     */
    @Test
    void turtlesimTopics() {
        RosRobotIO.Topics t = RosRobotIO.Topics.resolve(turtlesim(), null, null);
        assertEquals("/turtle1/cmd_vel", t.cmd());
        assertEquals("/turtle1/pose", t.odom());
        assertEquals(RosRobotIO.TURTLESIM_POSE, t.odomType());
        assertEquals("/scan", t.scan());
        assertTrue(t.summary().contains("lidar /scan (fallback)"), t.summary());
    }

    /**
     * Topics given on the command line always win.
     */
    @Test
    void overridesWin() {
        RosRobotIO.Topics t = RosRobotIO.Topics.resolve(turtlebot4(), "/scan_filtered", "/other_cmd");
        assertEquals("/scan_filtered", t.scan());
        assertEquals("/other_cmd", t.cmd());
        assertTrue(t.summary().contains("(given)"));
    }

    /**
     * When discovery fails, the TurtleBot 4 defaults are used.
     */
    @Test
    void failedDiscoveryUsesDefaults() {
        RosRobotIO.Topics t = RosRobotIO.Topics.resolve(RobotCapabilities.unknown("rosapi missing"), null, null);
        assertEquals("/scan", t.scan());
        assertEquals("/odom", t.odom());
        assertEquals("/cmd_vel_unstamped", t.cmd());
    }

    /**
     * Two lidars make turtle4j report LIDAR as ambiguous; {@code /scan} is preferred.
     */
    @Test
    void ambiguousLidarPrefersScan() {
        RosRobotIO.Topics t = RosRobotIO.Topics.resolve(discovered(
                "/front/scan", "sensor_msgs/msg/LaserScan",
                "/scan", "sensor_msgs/msg/LaserScan"), null, null);
        assertEquals("/scan", t.scan());
    }

    /**
     * A Turtlesim pose message becomes a pose with the same coordinates.
     *
     * @throws Exception if the test JSON cannot be parsed
     */
    @Test
    void turtlesimPose() throws Exception {
        RobotIO.Pose p = RosRobotIO.fromTurtlesimPose(JSON.readTree(
                "{\"x\":5.54,\"y\":5.5,\"theta\":1.57,\"linear_velocity\":0.0,\"angular_velocity\":0.0}"));
        assertEquals(5.54, p.x(), 1e-12);
        assertEquals(5.5, p.y(), 1e-12);
        assertEquals(1.57, p.theta(), 1e-12);
    }
}
