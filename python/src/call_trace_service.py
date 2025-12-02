import rclpy
from rclpy.node import Node
from mavs_simu.srv import TraceAttributes
import json
import time
from run_simulation import RouteData

class TraceClient(Node):

    def __init__(self):
        super().__init__('trace_service_test_client')
        self.client = self.create_client(TraceAttributes, 'trace_attributes')

        self.get_logger().info("Waiting for service...")
        self.client.wait_for_service()

    def send_request(self, lat1, lon1, lat2, lon2):
        req = TraceAttributes.Request()
        req.lat1 = lat1
        req.lon1 = lon1
        req.lat2 = lat2
        req.lon2 = lon2

        self.get_logger().info("Calling service...")
        future = self.client.call_async(req)

        rclpy.spin_until_future_complete(self, future)

        if future.result():
            self.get_logger().info("Service response received:")
            print("\n====== SERVER RESPONSE ======\n")
            json_string = future.result().result_json
            result_dict = json.loads(json_string)
            with open('data.json', "a") as file:
                file.write(json.dumps(result_dict, indent=4) + "\n")
            print(result_dict)
            print("\n=============================\n")
        else:
            self.get_logger().error("Service call failed")


def main():
    rclpy.init()
    node = TraceClient()

    FILENAME_TO_LOAD = "walking_route_data.json"

    # Instantiate the class
    data_loader = RouteData()
    delay_seconds = 1.0 / 3
    # Load the file
    if data_loader.load_route_from_file(FILENAME_TO_LOAD):
        
        ## Example A: Using the Generator (yield)
        print("\n--- Using the Generator (yield) ---")
        coord_stream = data_loader.get_route_data_generator()
        
        # Iterate over the generated coordinates
        request_coods = []
        for i, coord in enumerate(coord_stream):
            print(f"Generator Step {i+1}: Lat={coord[0]:.6f}, Lon={coord[1]:.6f}")
            request_coods.append(coord)
            if i % 2:
                node.send_request(
                    request_coods[0][0], request_coods[0][1],
                    request_coods[1][0], request_coods[0][1]
                )
                request_coods.clear()
            time.sleep(delay_seconds)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

