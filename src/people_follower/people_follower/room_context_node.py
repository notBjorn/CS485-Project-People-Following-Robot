
import time
import rclpy

from rclpy.node import Node
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String


class RoomContextNode(Node):

    def __init__(self):
        super().__init__('room_context_node')

        # Room-specific object weights
        self.room_rules = {
            "Kitchen": {
                "refrigerator": 10,
                "oven": 7,
                "microwave": 6,
                "sink": 2
            },

            "Bathroom": {
                "toilet": 10,
                "bathtub": 7,
                "sink": 2
            },

            "Living room": {
                "couch": 9,
                "tv": 5,
                "chair": 0.5
            },

            "Dining room": {
                "dining table": 8,
                "chair": 2
            },

            "Bedroom": {
                "bed": 10,
                "wardrobe": 5,
                "nightstand": 3
            }
        }

        # Normalize alternative object names
        self.aliases = {
            "sofa": "couch",
            "television": "tv",
            "table": "dining table"
        }

        # Remember recent detections
        self.memory = {}
        self.memory_duration = 5.0

        self.current_room = "Unknown"
        self.candidate_room = "Unknown"
        self.candidate_count = 0

        # Receive YOLO detections
        self.subscription = self.create_subscription(
            Detection2DArray,
            '/object_detection/detections',
            self.detection_callback,
            10
        )

        # Publish estimated room
        self.room_pub = self.create_publisher(
            String,
            '/room_context/current_room',
            10
        )

        # Evaluate room context twice per second
        self.timer = self.create_timer(
            0.5,
            self.update_room
        )

        self.get_logger().info(
            'Room-context recognition started'
        )

    def detection_callback(self, msg):

        now = time.monotonic()

        for detection in msg.detections:

            for result in detection.results:

                name = result.hypothesis.class_id.lower()
                confidence = result.hypothesis.score

                name = self.aliases.get(name, name)

                if confidence < 0.35:
                    continue

                self.memory[name] = (
                    confidence,
                    now
                )

    def update_room(self):

        now = time.monotonic()

        # Remove expired detections
        self.memory = {
            name: data
            for name, data in self.memory.items()
            if now - data[1] < self.memory_duration
        }

        scores = {}

        # Calculate confidence-weighted room scores
        for room, rules in self.room_rules.items():

            scores[room] = sum(
                weight * self.memory[obj][0]
                for obj, weight in rules.items()
                if obj in self.memory
            )

        ranked = sorted(
            scores.items(),
            key=lambda item: item[1],
            reverse=True
        )

        best_room, best_score = ranked[0]
        second_score = ranked[1][1]

        # Reject weak or ambiguous evidence
        if best_score < 3:
            best_room = "Unknown"

        elif best_score - second_score < 1.5:
            best_room = "Unknown"

        # Stabilize room transitions
        if best_room == self.candidate_room:
            self.candidate_count += 1
        else:
            self.candidate_room = best_room
            self.candidate_count = 1

        if self.candidate_count >= 3:

            if self.current_room != best_room:

                self.current_room = best_room

                self.get_logger().info(
                    f'Current room: {self.current_room}'
                )

        # Publish the current room
        message = String()
        message.data = self.current_room
        self.room_pub.publish(message)


def main(args=None):

    rclpy.init(args=args)
    node = RoomContextNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

