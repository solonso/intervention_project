import numpy as np
from tasks import Task


'''
    Subclass of Task, representing the 3D position task.
'''
# class Position3D(Task):
   
#     def __init__(self, name, desired, robot, link):
#         super().__init__(name, desired.reshape(3, 1))  # Ensure shape
#         self.num_joints = robot.getDOF()
#         self.J = np.zeros((3, self.num_joints))
#         self.err = np.zeros((3, 1))
#         self.link = link
#         # self.FFVelocity = np.zeros((3, 1))
#         # self.K = np.eye(3)
#         self.error_norm = []

#     def update(self, robot):
#         if robot is None:
#             raise ValueError("Robot instance is required for update.")

#         self.J = robot.getLinkJacobian(self.link)[0:3]
#         T = robot.getLinkTransformation(self.link)[0:3]
#         sigma = T[:3, 3].reshape(3, 1)
#         self.err = self.getDesired().reshape(3,1) - sigma.reshape(3,1)
#         self.error_norm.append(np.linalg.norm(self.err))

class Position3D(Task):
    def __init__(self, name, desired, link):
        """
        Initialize the Position3D task.

        Args:
        name (str): Title of the task.
        desired (numpy.ndarray): Desired sigma (goal).
        link (int): The link number.
        """
        super().__init__(name, desired)
        self.link = link
        self.J = np.zeros((3, self.link))
        self.err = np.zeros((3, 1))
        self.active = True

    def update(self, robot):
        """
        Update the task variables.

        Args:
        robot (Manipulator): Reference to the manipulator.
        """
        self.J = robot.getLinkJacobian(self.link)[0:3]  # Update task Jacobian
        k = robot.getLinkTransformation(self.link)[0:3, 3].reshape(3, 1)  # Get end-effector position
        self.err = self.getDesired().reshape(3, 1) - k  # Update task error
