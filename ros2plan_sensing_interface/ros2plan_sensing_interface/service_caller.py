import threading

from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


class ServiceCaller:
    """
    Calls services and waits for the answer, from any thread and also from a callback.

    rclpy.spin_until_future_complete() cannot be used for this: it spins the global executor, which
    raises an error when rclpy.spin() is already running it. The clients therefore belong to a node
    of their own, with an executor of its own that runs in the background.
    """

    def __init__(self, node_name):
        # use_global_arguments=False keeps the name: launch_ros passes the name of the main node
        # as a process-wide `-r __node:=` remap, which would rename this one too.
        self.node = Node(node_name, use_global_arguments=False)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def call(self, client, request, timeout_sec):
        """Return the response, or None if there is none within the time given."""
        answered = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(timeout_sec):
            client.remove_pending_request(future)
            return None
        return future.result()
