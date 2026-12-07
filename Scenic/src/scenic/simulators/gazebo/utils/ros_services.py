"""Call Gazebo's ROS services with bounded waits."""

import rclpy
from simulation_interfaces.msg import Result


class GazeboServiceTimeout(RuntimeError):
    def __init__(self, service, detail=None):
        # Callers use the service name to decide which operations can be retried.
        self.service = service
        message = f"Gazebo service timed out: {service}"
        super().__init__(f"{message} ({detail})" if detail else message)


def call_service(node, client, request, *, timeout=5.0):
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f"Gazebo service unavailable: {client.srv_name}")

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        # Stop tracking the client future. Gazebo may still finish the request.
        client.remove_pending_request(future)
        raise GazeboServiceTimeout(client.srv_name)

    response = future.result()
    result = response.result
    if result.result != Result.RESULT_OK:
        # gzserver can return its own timeout before our ROS response deadline.
        if (result.result == Result.RESULT_OPERATION_FAILED
                and result.error_message.lower().startswith("timed out")):
            raise GazeboServiceTimeout(client.srv_name, result.error_message)
        raise RuntimeError(
            f"{client.srv_name} failed ({result.result}): {result.error_message}"
        )
    return response
