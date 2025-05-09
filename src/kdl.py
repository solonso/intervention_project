import PyKDL as kdl
import numpy as np
import urdf_parser_py.urdf as urdf
from kdl_parser_py.urdf import treeFromUrdfModel
import xacro
import argparse

def compute_jacobian_kdl(chain: kdl.Chain, joint_positions: np.ndarray) -> np.ndarray:
    """
    Compute the geometric Jacobian for a given KDL chain and joint positions.

    Args:
        chain (kdl.Chain): A KDL chain defining the robot kinematics.
        joint_positions (np.ndarray): 1D array of joint angles/positions (length = chain.getNrOfJoints()).

    Returns:
        np.ndarray: A 6 x N matrix, where N is the number of joints.
    """
    n_joints = chain.getNrOfJoints()
    q = kdl.JntArray(n_joints)
    for i in range(n_joints):
        q[i] = joint_positions[i]

    jacobian_kdl = kdl.Jacobian(n_joints)
    jac_solver = kdl.ChainJntToJacSolver(chain)
    if jac_solver.JntToJac(q, jacobian_kdl) < 0:
        raise RuntimeError("Failed to compute Jacobian")

    return np.array([[jacobian_kdl[i, j] for j in range(n_joints)] for i in range(6)])

def build_chain_from_urdf(urdf_path: str, base_link: str, tip_link: str) -> kdl.Chain:
    """
    Builds a KDL chain from a XACRO/URDF file, resolving any xacro macros first.

    Args:
        urdf_path (str): Path to the XACRO or URDF file.
        base_link (str): Name of the base link.
        tip_link (str): Name of the tip link.

    Returns:
        kdl.Chain: The corresponding KDL chain.
    """
    # Process xacro to URDF XML string
    doc = xacro.process_file(urdf_path)
    urdf_xml = doc.toxml()

    # Parse robot
    robot = urdf.Robot.from_xml_string(urdf_xml)
    success, kdl_tree = treeFromUrdfModel(robot)
    if not success:
        raise RuntimeError("Failed to parse URDF into KDL tree")

    if kdl_tree.getNrOfJoints() == 0:
        raise RuntimeError("The KDL tree contains no joints. Check your base/tip links and xacro processing.")

    chain = kdl_tree.getChain(base_link, tip_link)
    if chain.getNrOfJoints() == 0:
        raise RuntimeError(f"No valid chain from '{base_link}' to '{tip_link}'. Verify link names.")

    return chain

# Example usage:
if __name__ == '__main__':
  

    parser = argparse.ArgumentParser(description="Compute the Jacobian of a robot using PyKDL and xacro-resolved URDF")
    parser.add_argument('--urdf',default="urdf/robot.urdf",  help="Path to the URDF file")
    parser.add_argument('--base',default="/base_footprint",  help="Name of the base link")
    parser.add_argument('--tip',default="/link8A",  help="Name of the tip link")    
    args = parser.parse_args()

    chain = build_chain_from_urdf(args.urdf, args.base, args.tip)
    joint_positions = np.zeros(chain.getNrOfJoints())  # Replace with actual joint values if needed

    J = compute_jacobian_kdl(chain, joint_positions)
    print("Jacobian (6xN):")
    print(J)
 