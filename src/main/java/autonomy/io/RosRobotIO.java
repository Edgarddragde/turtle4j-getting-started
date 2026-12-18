package autonomy.io;

import com.fasterxml.jackson.databind.JsonNode;
import com.javiergs.turtle4j.RobotCapabilities;
import com.javiergs.turtle4j.RosInterface;
import com.javiergs.turtle4j.TurtleCapability;
import com.javiergs.turtle4j.TurtleClient;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.Consumer;

/**
 * {@link RobotIO} for a ROS 2 robot over rosbridge, built on turtle4j's {@link TurtleClient}.
 * <p>
 * On connect, turtle4j discovers the robot's topics and {@link Topics#resolve} picks the lidar,
 * odometry and velocity topics from the result, so the same code drives the TurtleBot 4 and the
 * Turtlesim Docker simulator. The lidar topic is subscribed on connect and odometry only when a pose
 * listener is added. Velocity is published as {@code geometry_msgs/msg/Twist} and clamped to
 * {@link #MAX_LINEAR} and {@link #MAX_ANGULAR}.
 */
public final class RosRobotIO implements RobotIO {
    /** Highest forward or reverse speed sent to the robot, in m/s. Shared with the simulator. */
    public static final double MAX_LINEAR = 0.3;
    /** Highest turn rate sent to the robot, in rad/s. Shared with the simulator. */
    public static final double MAX_ANGULAR = 1.0;

    /** ROS type of lidar messages. */
    public static final String LASER_SCAN = "sensor_msgs/msg/LaserScan";
    /** ROS type of odometry messages. */
    public static final String ODOMETRY = "nav_msgs/msg/Odometry";
    /** Type of Turtlesim's pose messages, accepted as odometry. */
    public static final String TURTLESIM_POSE = "turtlesim/msg/Pose";
    /** ROS type of velocity commands. */
    public static final String TWIST = "geometry_msgs/msg/Twist";

    /**
     * The topics a {@link RosRobotIO} uses, and how each was chosen.
     *
     * @param scan lidar topic
     * @param odom odometry topic
     * @param odomType {@link #ODOMETRY} or {@link #TURTLESIM_POSE}
     * @param cmd velocity topic
     * @param summary one line per topic saying whether it was given, discovered or a fallback
     */
    public record Topics(String scan, String odom, String odomType, String cmd, String summary) {

        /**
         * Picks topics from a discovery snapshot. For each topic: an explicit override wins, then a
         * topic turtle4j recognized, then a discovered topic of the right type (preferring the
         * TurtleBot 4 name), then the TurtleBot 4 default.
         * <p>
         * Velocity needs this order because turtle4j only recognizes Twist topics ending in
         * {@code /cmd_vel}. The TurtleBot 4 takes Twist on {@code /cmd_vel_unstamped}, and its
         * {@code /cmd_vel} expects the stamped type.
         *
         * @param caps discovery snapshot from {@link TurtleClient#connect()}
         * @param scanOverride lidar topic to force, or null to choose
         * @param cmdOverride velocity topic to force, or null to choose
         * @return the chosen topics
         */
        public static Topics resolve(RobotCapabilities caps, String scanOverride, String cmdOverride) {
            StringBuilder summary = new StringBuilder("discovery " + caps.getDiscoveryStatus());
            String scan = pick(caps, TurtleCapability.LIDAR, LASER_SCAN, scanOverride, "/scan", "lidar", summary);
            String cmd = pick(caps, TurtleCapability.VELOCITY, TWIST, cmdOverride, "/cmd_vel_unstamped", "velocity", summary);
            String odom = pick(caps, TurtleCapability.ODOMETRY, ODOMETRY, null, null, "odometry", summary);
            String odomType = ODOMETRY;
            if (odom == null) {
                odom = firstOfType(caps, TURTLESIM_POSE, null);
                if (odom != null) {
                    odomType = TURTLESIM_POSE;
                    summary.append(" (Turtlesim pose ").append(odom).append(')');
                } else {
                    odom = "/odom";
                    summary.append(" /odom (fallback)");
                }
            }
            return new Topics(scan, odom, odomType, cmd, summary.toString());
        }

        /**
         * Chooses one topic and appends how it was chosen to the summary.
         *
         * @param caps discovery snapshot
         * @param capability turtle4j capability for this topic
         * @param type required ROS type
         * @param override topic to force, or null
         * @param fallback topic to use when nothing is found, or null to return null
         * @param label name used in the summary
         * @param summary builder to append to
         * @return the chosen topic, or null if nothing was found and there is no fallback
         */
        private static String pick(RobotCapabilities caps, TurtleCapability capability, String type,
                                   String override, String fallback, String label, StringBuilder summary) {
            summary.append(", ").append(label).append(' ');
            if (override != null) {
                summary.append(override).append(" (given)");
                return override;
            }
            RosInterface found = caps.isAvailable(capability) ? caps.getInterface(capability) : null;
            if (found != null && type.equals(found.getType())) {
                summary.append(found.getName()).append(" (discovered)");
                return found.getName();
            }
            String typed = firstOfType(caps, type, fallback);
            if (typed != null) {
                summary.append(typed).append(" (discovered by type)");
                return typed;
            }
            if (fallback != null) summary.append(fallback).append(" (fallback)");
            return fallback;
        }

        /**
         * Finds an unrecognized discovered topic of a given type.
         *
         * @param caps discovery snapshot
         * @param type ROS type to look for
         * @param preferred name to return if it is among the matches, or null
         * @return the preferred match, else the first match, else null
         */
        private static String firstOfType(RobotCapabilities caps, String type, String preferred) {
            String first = null;
            for (RosInterface extra : caps.getExtras()) {
                if (!type.equals(extra.getType())) continue;
                if (extra.getName().equals(preferred)) return preferred;
                if (first == null) first = extra.getName();
            }
            return first;
        }
    }

    private final TurtleClient client;
    private final String endpoint;
    private final Topics topics;

    private final List<Consumer<Scan>> scanListeners = new CopyOnWriteArrayList<>();
    private final List<Consumer<Pose>> poseListeners = new CopyOnWriteArrayList<>();
    private volatile boolean commanded;
    private boolean odomSubscribed;

    private RosRobotIO(TurtleClient client, String endpoint, Topics topics) {
        this.client = client;
        this.endpoint = endpoint;
        this.topics = topics;
    }

    /**
     * Connects, discovers the robot's topics, prints which ones were chosen, and subscribes to the
     * lidar.
     *
     * @param endpoint rosbridge URL, for example {@code ws://192.168.185.3:9090} or {@code ws://localhost:9090}
     * @param scanTopic lidar topic to force, or null to discover it
     * @param cmdVelTopic velocity topic to force, or null to discover it
     * @return a connected robot
     * @throws Exception if the connection or subscription fails
     */
    public static RosRobotIO connect(String endpoint, String scanTopic, String cmdVelTopic) throws Exception {
        TurtleClient client = new TurtleClient(endpoint);
        try {
            Topics topics = Topics.resolve(client.connect(), scanTopic, cmdVelTopic);
            System.out.println("Topics: " + topics.summary());
            RosRobotIO io = new RosRobotIO(client, endpoint, topics);
            client.subscribe(topics.scan(), LASER_SCAN, msg -> {
                Scan scan = Scan.fromJson(msg);
                for (Consumer<Scan> listener : io.scanListeners) listener.accept(scan);
            });
            return io;
        } catch (Exception ex) {
            client.close();
            throw ex;
        }
    }

    /**
     * @return the topics chosen at connect time
     */
    public Topics topics() {
        return topics;
    }

    @Override
    public void addScanListener(Consumer<Scan> listener) {
        scanListeners.add(listener);
    }

    /**
     * Registers a pose listener and subscribes to the odometry topic on first use.
     */
    @Override
    public synchronized void addPoseListener(Consumer<Pose> listener) {
        poseListeners.add(listener);
        if (odomSubscribed) return;
        boolean turtlesim = TURTLESIM_POSE.equals(topics.odomType());
        client.subscribe(topics.odom(), topics.odomType(), msg -> {
            Pose pose = turtlesim ? fromTurtlesimPose(msg) : Pose.fromOdometryJson(msg);
            for (Consumer<Pose> l : poseListeners) l.accept(pose);
        });
        odomSubscribed = true;
    }

    @Override
    public void setVelocity(double linear, double angular) {
        commanded = true;
        double v = clamp(linear, MAX_LINEAR);
        double w = clamp(angular, MAX_ANGULAR);
        client.publish(topics.cmd(), TWIST, Map.of(
                "linear", Map.of("x", v, "y", 0.0, "z", 0.0),
                "angular", Map.of("x", 0.0, "y", 0.0, "z", w)));
    }

    @Override
    public String describe() {
        return "ROS " + endpoint + " " + topics.scan();
    }

    /**
     * Sends a stop if this instance ever commanded motion, then closes the connection.
     */
    @Override
    public void close() {
        if (commanded) {
            try {
                stop();
            } catch (RuntimeException ex) {
                System.err.println("Stop on close failed: " + ex.getMessage());
            }
        }
        client.close();
    }

    /**
     * Converts a Turtlesim pose message, which has no header, to a pose stamped with the current time.
     *
     * @param msg a {@code turtlesim/msg/Pose} message
     * @return the pose
     */
    static Pose fromTurtlesimPose(JsonNode msg) {
        return new Pose(System.currentTimeMillis(),
                msg.path("x").asDouble(), msg.path("y").asDouble(), msg.path("theta").asDouble());
    }

    /**
     * Limits a value to {@code [-limit, limit]}, mapping NaN and infinity to zero.
     *
     * @param value value to clamp
     * @param limit largest magnitude allowed
     * @return the clamped value
     */
    private static double clamp(double value, double limit) {
        if (!Double.isFinite(value)) return 0.0;
        return Math.max(-limit, Math.min(limit, value));
    }
}
