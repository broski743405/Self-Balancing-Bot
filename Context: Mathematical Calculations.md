Rotation of L2 around the Servo axis creates the resulting vertical adjustment and angle changes

According to the camera, the ball is some 2D vectored distance from the centroid
The PID sensitivity changes how significantly the camera distance gets converted into 3D angles for the server to follow

Camera 2D View --> Top View 2D Vector Analysis --> Vector to Angle PID Const. --> Rotation Commands about X and Y --> Servo L2 Linkages change vertical displacement

L1 represents the total distance between the Servo axis and the ball joint atop L3
L1 = , L2 =, L3 =

Initial Positions:
Change in Position(Velocity):
Change in Velocity(Acceleration):

Platform Angle Calcs:
Take Triangle ABC
AE, CD, and BF are your Medians
Centroid/Origin Z is the center point for all rotations to be around

Rotations around the Y axis Can be handled by points A and C
Angle around Y-axis = tan^-1(Δh(@point C or A)/AZ)

Stack the height Changes: 
  Change in rotation around X-axis:    ΔAX    ΔBX    ΔCX
  Change in rotation around Y-axis:    ΔAY    ΔBY    ΔCY
  _______________________________________________________ + 
                            Total:     ΔA    ΔB    ΔC             
