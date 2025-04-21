import numpy as np


def rotZ(angle):
    c = np.cos(angle)
    s = np.sin(angle)
    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ])

# def transX(dist):
#     T = np.eye(4)
#     T[0, 3] = dist
#     return T

# def transZ(dist):
#     T = np.eye(4)
#     T[2, 3] = dist
#     return T


def transX(a):
    return np.array([
        [1, 0, 0, a],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

def transY(a):
    return np.array([
        [1, 0, 0, 0],
        [0, 1, 0, a],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

def transZ(d):
    return np.array([
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, d],
        [0, 0, 0, 1]
    ])

def rotation_x(theta):
    ct = np.cos(theta)
    st = np.sin(theta)
    return np.array([
        [1, 0, 0, 0],
        [0, ct, -st, 0],
        [0, st, ct, 0],
        [0, 0, 0, 1]
    ])

def rotation_z(theta):
    ct = np.cos(theta)
    st = np.sin(theta)
    return np.array([
        [ct, -st, 0, 0],
        [st, ct, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])


def DLS(A, damping):
    """
    Implements the Damped Least Squares (DLS) inverse.
    
    Parameters:
      A: The matrix for which to compute the DLS inverse.
      damping: Damping constant (lambda).
      
    Returns:
      The damped pseudo-inverse of matrix A.
    """
    # Compute A * A^T
    ATA = A @ A.T
    # Compute the damped inverse term
    damped_inv = np.linalg.inv(ATA + damping**2 * np.identity(ATA.shape[0]))
    # Return the DLS pseudo-inverse: A^T * (A A^T + lambda^2 I)^{-1}
    return A.T @ damped_inv

 
def robotPoints3D(T):
    '''
        Function extracts the characteristic 3D points of a kinematic chain based on a list of transformations
        that describe it.

        Arguments:
        T (list of Numpy array): List of 4x4 homogeneous transformation matrices representing the kinematics 
                                  from the base frame to each subsequent link.

        Returns:
        (Numpy array): An array of 3D points (shape: 3 x N) where each column is a point.
    '''
    P = np.zeros((3, len(T)))
    for i in range(len(T)):
        P[:, i] = T[i][0:3, 3]  # Extract x, y, and z components
    return P
