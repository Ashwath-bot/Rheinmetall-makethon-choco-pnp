

 // forward kinematics: (theta1, theta2, theta3) -> (x0, y0, z0)
 // returned status: 0=OK, -1=non-existing position
int delta_calcForward (const float e, const float f, const float re, const float rf,
        float theta1, float theta2, float theta3, float *x0, float *y0, float *z0);


// inverse kinematics: (x0, y0, z0) -> (theta1, theta2, theta3)
 // returned status: 0=OK, -1=non-existing position
int delta_calcInverse (const float e, const float f, const float re, const float rf,
        float x0, float y0, float z0, float *theta1, float *theta2, float *theta3);





#define HOME_DEG (-55.0f)
int angles_from_home_xyz(float x, float y, float z, float *a, float *b, float *c);
int robot_angles_from_home_xyz(float x, float y, float z, float *a, float *b, float *c);
