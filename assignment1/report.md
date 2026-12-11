# 1
## 1.1
4 operational definition of robot that i think robot need:
1) Sensing: to know the state of enviroment
2) Thinking: to make decision
3) Moving: to change the state of enviroment
4) Closed-loop adaptation: adapt the enviroment to achieve the goal

classify: 1) a car with adaptive cruise control, 2) a room thermostat, 3) a robot vacuum, and 4) an industrial arm replaying a fixed recorded trajectory
1) car with adaptive cruise control:
- sensing: lidar/radar/camera
- thinking: controller
- moving: partial support
- closed-loop adaptation: yes target-> action -> measure -> compare -> adjust -> target 
-> No, just a support features

2) room thermostat:
- sensing: thermistor/IR
- thinking: controller
- moving: no
- closed-loop adaptation: yes target-> action -> measure -> compare -> adjust -> target 
-> No

3) robot vacuum
- sensing: lidar/IR/camera
- thinking: controller
- moving: yes
- closed-loop adaptation: yes target-> action -> measure -> compare -> adjust -> target 
-> Yes

4) industrial arm replaying a fixed recorded trajectory
- sensing: encodeer
- thinking: controller
- moving: yes
- closed-loop adaptation: no, just loop
-> No

## 1.2
A warehouse picking robot is a mobile base carrying an arm
- Body: for arm: maximum payload (kg)
- Space : for arm: maximum reach (m)
- Motion: for mobile base: maximum velocity (m/s), maximum acceleration (m/s^2)
- Control: for arm/mobile base: error (mm)

# 2
## 2.1
summary:
i=30
n_M= 6000 (rpm)
r_d= 33(mm) =0.033(m)
H=0.8
t_m= 0.02 (N.m)

(a) v_d=?
v_d = (2*pi*r_d*n_d) = (2*pi*r_d*n_M)/(60*i) = (2*pi*0.033*6000)/(60*30) = 0.6911 (m/s) 

(b) t_d= ?
t_d= t_m * i * H= 0.02 * 30 * 0.8= 0.48 (N.m)

(c) i2=10 | v_d2 =?, t_d2 = ?
v_d2= v_d* i / i2 = 0.6911 * 30 / 10 = 2.0733 (m/s)
t_d2 = t_d * i2 / i = 0.48 * 10 / 30  = 0.16  (N.m)

## 2.2
- links: chassis plate, 2 drive wheels, rear caster wheel
- joints: 2 wheel axles, caster
- actuators: 2 DC gear motors, motor driver
- sensors: IMU, wheel encoders, camera, distance sensor, line sensors
- controller: microcontroll
- power: battery pack

DC gear motors plays two roles: actuator (create moment) and sensor (encoder measure velocity)

## 2.3
- ball joint have 3 dof of revolution -> need 3 revolute axes intersect at a single point joints to create (ϕ, θ, ψ) -> the wrist of a robot arm.
- universal joint have 2 dof of revolution -> need 2 revolute axes intersect at a single point joints to create (α, β) -> steering column.

### 3
## 3.1

Use the planar formula | (a) a planar 3R arm, (b) a four-bar linkage, (c) a five-bar
linkage, (d) the slider-crank mechanism inside a car engine
f = m(N-1-J)+ Σ f_i with m = 3 (planar)
(a) N=4, J=3, Σ f_i= 3 -> f = 3(4-1-3)+ 3 = 3
(b) N=4, J=4, Σ f_i= 4 -> f = 3(4-1-4)+ 4 = 1
(c) N=5, J=5, Σ f_i= 5 -> f = 3(5-1-5)+ 5 = 2
(d) N=4, J=4, Σ f_i= 4 -> f = 3(4-1-4)+ 4 = 1

## 3.2
use the spatial formula | A Stewart platform include: joins a top plate to a fixed base with six
legs. Each leg has a universal joint (2 DOF), a prismatic joint (1 DOF) and a ball joint (3 DOF).

f = m(N-1-J)+ Σ f_i with m = 6 (spatial)

- find N
we have 1 fixed base link, 1 top plate so temporary the N = 2.
next we have 6 legs, each leg has a universal joint (2 DOF), a prismatic joint (1 DOF) and a ball joint (3 DOF) -> it means we have 2 link each leg -> N = 2 + 6*2 = 14

- find J
easly to count the number of joint : 6 universal joint (2 DOF), 6 prismatic joint (1 DOF) and 6 ball joint (3 DOF) -> J = 6 + 6 + 6 = 18

- find Σ f_i
as we meantion above that we have 6 universal joint (2 DOF), 6 prismatic joint (1 DOF) and 6 ball joint (3 DOF) -> Σ f_i= 6*2 + 6*1 + 6*3 = 12 + 6 + 18 = 36

-> f= m(N-1-J)+ Σ f_i = 6(14-1-18)+36 = 6 

## 3.3
- 2D: to fix a point u need 2 coordinates (x,y) and the object just can revolute in the flat -> 3 DOF
- 3D: to fix a point u need 3 coordinates constrain (x,y,z) and the object can revolute freely around 3 axes -> 6 DOF
- To perform general tasks in 3D space (such as welding, painting, or picking and placing objects), a robot's end-effector (tool/gripper) must be able to reach any arbitrary position (3 DOF) at any arbitrary orientation (3 DOF)—totaling 6 DOF. Since each standard single-axis joint (revolute or prismatic) contributes 1 DOF, an industrial manipulator requires a minimum of 6 independent joints to achieve full spatial dexterity.
- The seventh joint creates kinematic redundancy -> provide multiple solutions to reach the same end-effector pose

# 4
## 4.1
summary:
L1 = L2 = 1(m)
q1=(90,-90), q2=(30,60)

we have:
x=L1*cos(θ1)+L2*cos(θ1+θ2)
y=L1*sin(θ1)+L2*sin(θ1+θ2)
so:
- q1: x = 1*cos(90)+1*cos(90-90) = 1
      y = 1*sin(90)+1*sin(90-90) = 1
- q2: x = 1*cos(30)+1*cos(30+60) = 0.866          
      y = 1*sin(30)+1*sin(30+60) = 1.5

## 4.2
- we need normalise angles to avoid using identical phrasings
- f(denta) = 180 - ((180-θ) mod 360)
- 20 -> 350: 
denta = 20 - 350 = -330
f(-330) = 180 - (180 - (-330) mod 360) = 30

## 4.3
code in assignment1/cspace.py (L1 = 1.0 m, L2 = 0.8 m, pillar (1.2, 0.6) m, r = 0.25 m, 180 × 180 grid at 2 step).

(a)(b)(c) Point-to-segment collision check (t clamped to [0, 1], d <= 0.25 m); torus BFS (% 180) from (0, 0) to (90°, 0°) finds shortest path in 135 steps (without wrap-around, no path exists).
(d) Blocked fraction: 1338 / 32400 = 0.0413 (4.13%). Physically, the arm stays straight (θ2 = 0) and rotates θ1 clockwise by 270 (0 -> 358 -> 270 -> 180 -> 90) around the back to avoid the pillar.

## 4.4
-each revolute joint wraps (0 ≡ 360, a circle S^1), so two joints glue left-right and top-bottom edges of the square into a torus (S^1 × S^1).
-planning consequence: opposite edges (0 and 358) are real neighbours, so shortest paths can cross boundaries (essential in 4.3).
-interpolation consequence: naive linear interpolation from 350 to 10 goes backward 340 through 180 instead of the shortest +20 turn across 0.
# 5
## 5.1
A,B,P make a triangle
v1 is vector of L1 start with origin A and end with point B
v2 is vector of L2 start with B and end with point P
-> p = v1 + v2 is vector of d start with A and end with point P -> |p| = |v1|+|v2|

using the triangle inequality, we have
|AB-BP| < |AP| < |AB|+|BP| <=> |v1-v2| < |p| < |v1+v2| <=> |L1-L2| < d < |L1+L2|
the "=" <=> P lie on the line segment of AB -> dmax = L1 + L2, 
            or P duplicate with A -> dmin = |L1-L2|

## 5.2
we have L1 = 2(m), L2 = 1(m) , P(2.5, 0) 
we have:
x=L1*cos(θ1)+L2*cos(θ1+θ2)=xP
y=L1*sin(θ1)+L2*sin(θ1+θ2)=yP
-> x^2+y^2= L1^2+L2^2+2L1L2cosθ2= xP^2+yP^2 
->cosθ2 = (x^2+y^2-L1^2-L2^2)/2L1L2 = (2.5^2-2^2-1^2)/(2*2*1) = 0.3125
->θ2= ±arccos(0.3125)= +-71.8
->θ1= atan2(yP,xP) − atan2(L2 sin θ2, L1+ L2 cos θ2) 

s1: θ2 = 71.79 -> θ1 = -22.33
s2: θ2 = -71.79 -> θ1 = 22.33

## 5.3
we have 0° ≤ θ2 ≤ 150° 
-> s2 removed 
-> rmax,new= rmax,old = L1+L2= 3 <=> θ1=θ2= 0
-> rmin,new= sqrt(L12​+L22​+2L1​L2​cosθ2​) = 1.24 

# 6
## 6.1
v = (vL+vR)/2 = (0.1+0.2)/2 = 0.15 (m/s)
ω = (vR-vL)/b = (0.2-0.1)/0.15 = 0.667 (rad/s)
R= v/ω = 0.15/0.667 = 0.225 (m)

## 6.2
we have: ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω
we need to prove: ẋ sin θ − ẏ cos θ = 0
-> left= v cos θ * sin θ - v sin θ * cos θ = 0 = right

## 6.3
- a train just can move in track -> holonomic constraint
- robot can move anywhere, the function is just nonholonomic constraint

## 6.4
- advantage: 
+) move flexibly
+) perform difficult tasks
- disadvantage:
+) connect complicated
+) high cost

# 7
## 7.1
- Proprioceptive:
+) Wheel encoders: drift odem
+) IMU: drift heading
- Exteroceptive:
+) Distance sensors: incorrect distance measurement
+) Line sensors: light interference
+) Camera: can't ditect object

## 7.2
D=10(m)
(a) e_a= D* 1%= 10*0.01 = 0.1(m)
(b) e_b= D* sin(1)= 0.17452406437(m)
-> heading error ís important problems

## 7.3
we have:
- wheel odemetry x1= 5.0 (m), ơ1 = 0.2(m)
- distance sensor x2= 5.3 (m), ơ2= 0.1(m)
 
not only that:
w1=1/ơ1^2; w2=1/ơ2^2 with ơ is precision
-> x= (w1x1+w2x2)/(w1+w2) ; ơ= 1/sqrt(w1+w2)

w1=1/0.2^2 = 25
w2=1/0.1^2 = 100
x = (25*5+100*5.3)/(25+100) = 5.24 (m)
ơ = 1/sqrt(25+100) = 0.08944 (m)
-> x = 5.24 +/- 0.09 (m)

# 8
## 8.1
summary
v= 0.5 (m/s)
f= 10Hz; tsw= 0.1(s)
a=2(m/s^2)

-> treac= 1/f + tsw
we have d= x0+ v*treac + v^2/(2a)
         = 0 +0.5*(1/10+0.1)+0.5^2/(2*2)=0.1625(m)

-> i think "0.3 m" safety threshold is a good choise to prevent unexpected problem (noise, delay, friction,...)

## 8.2
the emergency stop should cut motor power than end a signal to the ESP32 bcs then signal have a delay

## 8.3
- friction
- motor 
- sensor (noise, delay, friction,...)

# 9
## 9.1
o(t+1) =f(ot,at) with ot: observation at t; at: action at t; f: function logic of env; o(t+1): observation at t+1
+) physics sim is writed by human 
+) world model is self-learning by data

## 9.2
after 1 t the robot creates an error so during in a time this make error make larger -> compounding error

## 9.3
- Final Displacement Error
- Collision violation rate

# 10
scan.py

result:
(base) tuanminh@tm:~$ cd ~/robot-ws
python assignment1/scan.py
10.1 Valid points shape: (354, 2) (N = 354)

10.2 Detected 3 obstacles (< 3.0 m):
  Obstacle 1: angles 30°..40° (span = 10°, 11 beams), mean_dist = 1.200 m, centroid = (0.981, 0.687) m
  Obstacle 2: angles 175°..185° (span = 10°, 11 beams), mean_dist = 2.000 m, centroid = (-1.997, 0.000) m
  Obstacle 3: angles 260°..270° (span = 10°, 11 beams), mean_dist = 0.800 m, centroid = (-0.070, -0.796) m

10.3 Benchmark (1000 runs):
  Vectorized NumPy: 7.91 ms
  Plain Python loop: 75.76 ms
  Speed-up: 9.58x

# 11
## 11.1
R = [cosθ -sinθ, sinθ cosθ]
-> R^T = [cosθ sinθ, -sinθ cosθ]
1) R^T*R= [1 0, 0 1]
2) det(R)= cosθ*cosθ + sinθ*sinθ =1 
3) R(a)R(b)= [cosa -sina, sina cosa]*[cosb -sinb, sinb cosb]=  [cosacosb-sinasinb -cosasinb-sinbcosa, sinacosb+cosasinb cosacosb-sinasinb]= [cos(a+b) -sin(a+b), sin(a+b) cos(a+b)]=R(a+b)

## 11.2
T(x,y,θ) = [cosθ -sinθ x, sinθ cosθ y, 0 0 1]
we have θ=90 and (x,y)=(2,1)
Twr= T(2,1,90)= [0 -1 2, 1 0 1, 0 0 1]
Trl= T(0.1,0,0)= [1 0 0.1, 0 1 0, 0 0 1]
pw=Twr*Trl*pl = [0 -1 2, 1 0 1.1, 0 0 1]*[xl yl 1]= [2 -yl, 1.1 +xl, 1]

## 11.3
T = [R t, 0 1]
-> T^-1 = [R^T -R^Tt, 0 1] = [cosθ sinθ -(xcosθ+ysinθ), -sinθ cosθ xsinθ-ycosθ, 0 0 1]
we have R = [0 -1, 1 0], R^T = [0 1, -1 0] and t = [2, 1]
-> -R^Tt = -[0 1, -1 0][2, 1] = -[1, -2] = [-1, 2]
-> T^-1 = [0 1 -1, -1 0 2, 0 0 1] 
pR =T^-1*pw = [0 1 -1, -1 0 2, 0 0 1]*[3, 1, 1] = [0, -1, 1]

## 11.4
test_transforms.py, transforms.py

# 12
## 12.1
(a) complie error
(b) linker error

## 12.2
#include <algorithm>  // std::clamp

class Motor {
public:
    Motor(int pwm_pin, int in1_pin, int in2_pin)
        : pwm_pin_(pwm_pin), in1_pin_(in1_pin), in2_pin_(in2_pin) {}

    void setSpeed(float speed) {
        speed = std::clamp(speed, -1.0f, 1.0f);
        applyHardware(speed);
    }

    void stop() {
        setSpeed(0.0f);
    }

    ~Motor() {
        stop();
    }

private:
    int pwm_pin_;
    int in1_pin_;
    int in2_pin_;

    void applyHardware(float speed);  // ghi hướng (in1_/in2_) & PWM ra phần cứng
};

## 12.3
(a) runtime - silent memory leak bcs don't call delete during loop
(b) compile error: std::unique_ptr just only one own
(c) runtime — silent memory leak: x->peer = y and y->peer = x

# 13
## 13.1
            + V_battery 
                  |
            ______________
           |             |
         [D1]          [D2]
           |             |
           +---(  M  )---+
           |             |
         [D3]          [D4]
           |             |
          GND           GND
- Forward: D1=D4=1, D2=D3=0 -> V -> D1 -> M -> D4 -> GND
- Reverse: D2=D3=1, D1=D4=0 -> V -> D2 -> M -> D3 -> GND

- Shoot through: D1=D3=1 or D2=D4=1 -> V -> GND
- can make shoot-through

## 13.2
summary:
Vm= 6(V)
Vb= 8.4(V)

we have D= Vm/Vb= 6.0/8.4= 0.7143 (D: duty)
we can easily see that D and Vb inversely proportional, so when battery decrease, D increase to ballance the Vm
using encoder feedback (v_measure), the controller calcultatés the velocity error (v_target- v_measure) then automatic adjust the duty cycle to control the targer velocity

## 13.3
- 100Hz: It falls inside the human hearing range (causing annoying motor whine) and creates high current ripple, making low-speed rotation jerky.
- 1MHz: It causes severe MOSFET switching losses (overheating the driver), high electromagnetic interference (EMI), and excessive inductive impedance in the motor coils.

## 13.4
- Mode:
+) Foward: AIN1: 1, AIN2: 0, OUT1: 1, OUT2: 0 
+) Reverse: AIN1: 0, AIN2: 1, OUT1: 0, OUT2: 1
+) Stop/Coast: AIN1: 0, AIN2: 0, OUT1: OFF, OUT2: OFF
+) Brake: AIN1: 1, AIN2: 1, OUT1: 0, OUT2: 0

- the physical difference:
+) Stop/Coast: the velocity decrease by friction
+) Brake: the controller create electric moment that hinder the direction of rotation

- when velocity at 0.3 (m/s) use brake to avoid coast

# 14
## 14.1
delivered on branch `assignment1` with >= 8 focused commits in imperative mood (verified with `git log --oneline`).

## 14.2
added `assignment1/Dockerfile` (`python:3.11-slim`, copies `requirements.txt` first for layer caching, default `CMD ["pytest", "-q"]`).
verification:
- `cd assignment1 && docker build -t assignment1 .`
- `docker run --rm assignment1` -> **12 passed in 0.07s**.

## 14.3
pull request opened from `assignment1` to `main` covering scope, how to run, test results, and known limitations; merged only after review approval.

## 14.4
added `.github/workflows/tests.yml` at repo root to run `pytest -v` on every push and pull request, with GitHub branch protection on `main` requiring the `pytest` check to pass before merging.

# 15
## 15.1
summary
nM= 3000(rpm); rd=5(cm)=0.05(m)
i = 20
(a) nd= nM/i = 3000/20 = 150
(b) vd= 2*pi*rd*nd/60 = 2*3.14*0.05*150/60= 0.785(m/s)
(c) t= s/vd= 5/0.785 = 6.37(s)

## 15.2
f = m(N-1-J)+ Σ f_i 
(a) m=3, N=6, J=7, Σ f_i= 7 -> f = 3(6-1-7)+ 7 = 1 -> need 1 motor
(b) m=6, N=8, J=7, Σ f_i= 7 -> f = 6(8-1-7)+ 7 = 7 -> need 7 motor

## 15.3
summary
rd = 4(cm)=0.04(m)
ne= 1024 (tick/revolution)
(a) stick= 2*pi*rd/ne= 2*3.14*0.04/1024 = 0.000245 (m) = 0.245 (mm)
(b) s5000= stick*5000= 0.245*5000= 1225 (mm)
(c) encorder is propioceptive sensor bcs it measure the state inside of robot

## 15.4
summary
b= 0.3 (m), vL =0.2(m/s), vR= 0.4(m/s)
(a) v= vL+vR/2= (0.2+0.4)/2 = 0.3 (m/s)
(b) ω= (vR-vL)/b = (0.4-0.2)/0.3 = 0.667 (rad/s)
(c) R= v/ω= 0.3/0.667 = 0.45 (m)
(d) t = 0/w= pi/(2*0.667) = 2.355 (s)
s= v*t= 0.3*2.355 = 0.7065 (m)

## 15.5
x=L1*cos(θ1)+L2*cos(θ1+θ2)= 0.5*cos(30)+0.3*cos(30+45)= 0.5107(m)   
y=L1*sin(θ1)+L2*sin(θ1+θ2)= 0.5*sin(30)+0.3*sin(30+45)= 0.5398(m)

## 15.6
(a) rmax= L1+L2 = 0.5+0.3= 0.8(m)
    rmin= |L1-L2|= |0.5-0.3| =0.2(m)
(b) A= pi*(rmax^2-rmin^2) = 3.14*(0.8^2-0.2^2)= 1.884(m^2)
(c) B(0.7, 0.5); C(0.1, 0.15)
we have rmin^2 <= d^2 <= rmax^2
rB^2= xB^2+yB^2= 0.7^2+0.5^2=0.74 (m^2) -> out
rC^2= xC^2+yC^2= 0.1^2+0.15^2=0.0425 (m^2) -> out

## 15.7
we have L1 = L2 = 1(m) , P(1, 1) 
we have:
x=L1*cos(θ1)+L2*cos(θ1+θ2)=xP
y=L1*sin(θ1)+L2*sin(θ1+θ2)=yP
-> x^2+y^2= L1^2+L2^2+2L1L2cosθ2= xP^2+yP^2 
->cosθ2 = (x^2+y^2-L1^2-L2^2)/2L1L2 = (1^2+1^2-1^2-1^2)/(2*1*1) =0 
->θ2= ±90
->θ1= atan2(yP,xP) − atan2(L2 sin θ2, L1+ L2 cos θ2) 

s1: θ2 = 90 -> θ1 = 0
s2: θ2 = -90 -> θ1 = 90

## 15.8
R(90°) = [0 -1, 1 0], tR = [2, 3] ->R(90°)^T = [0 1, -1 0]
(a) P = (1,0), Q = (0,5; −0,5)
P: pW= R*pP+tR= [0 -1, 1 0]*[1, 0]+ [2, 3]= [2, 4]
Q: pW= R*pQ+tR= [0 -1, 1 0]*[0.5, -0.5]+ [2, 3]= [2.5, 3.5]

(b) M(2,1)
M: pM=R^T*(pW-tR)= [0 1, -1 0] * ([2, 1]-[2, 3])= [-2, 0]

## 15.9
we have:
- GPS x1 = 10.0 (m), ơ1 = 0.5 (m)
- wheel odem x2 = 10.6 (m), ơ2 = 0.3 (m)
not only that:
w1 = 1/ơ1^2; w2 = 1/ơ2^2 with w is precision
-> x = (w1x1 + w2x2)/(w1 + w2) ; ơ = 1/sqrt(w1 + w2)
w1 = 1/0.5^2 = 4
w2 = 1/0.3^2 = 11.11
x = (4*10.0 + 11.11*10.6)/(4 + 11.11) = 10.44 (m)
ơ = 1/sqrt(4 + 11.11) = 0.26 (m)
-> x = 10.44 +/- 0.26 (m)

## 15.10
e1= 20* sin(1)= 0.349(m)
e2= 50* sin(2)= 1.745(m)
-> cumulative error over time

## 15.11
summary
v= 1.2 (m/s)
t=0.2(s)
a=2(m/s^2)

(a) we have d= x0+ v*t + v^2/(2a)
         = 0 +1.2*0.2+1.2^2/(2*2)= 0.6(m)
(b) dsafe= dstop+ margin = 0.6 +0.2 =0.8 (m)

## 15.12
(a) N=2 -> total= 360^2= 129600
(b) N=6 -> total= 360^6= 2.18*10^15
(c) t= 2.18*10^15/10^9= 2.18*10^6(s)

# 16
## 16.1
(a) a standard differential-drive robot has two fixed-axis drive wheels that roll without slipping. Mathematically, its lateral velocity in the robot's local frame is strictly constrained to zero
(b) turn left 90, drive straight foward by 0.3 m -> turn right 90 
(c) slide through to charging dock but high cost

## 16.2
(a) we have d= x0+ v*t + v^2/(2a)
             = 0 +1.0*0.25+1.0^2/(2*1.5)= 0.5833(m)
dstop= 0.5 -> doesn't stop in time
(b) v= a[−t + sqrt(t² + 2d/a)] = 1.5[-0.25 +sqrt(0.25^2 +2*0.5/1.5)]= 0.9(m/s)
(c) LiDAR and Camera: measure distance and detect object

## 16.3
(a) rmax= L1+L2 = 0.6+0.4= 1.0(m)
    rmin= |L1-L2|= |0.6-0.4| =0.2(m)
-> not reach A and B

(b) fix location of box
(c) 
- loss of inverse kinematics
- workspace reduction

## 16.4
(a) e= 50*sin(2) =1.74(m)
(b) we have clearance = (3-1)/2 =1 (m) -> hit the wall
(c) LiDAR to measure distance

## 16.5
(a)
- wheel slip and floor friction
- rotational inertia mismatch
- actuator and control latency
- motor dynamics and voltage sag
(b) 
- decrease the angular speed
- compare encoder vs grouth truth
(c)
- system identification:
- domain randomization
- predictive control

## 16.6 
(a) spins on the spot: two motor both shafts clockwise
(b)
- hardware: swap side one of two motor
- software: change code 
(c) chose software code -> not change hardware when you can easily fix

# P
## P1
frame chain: camera_optical_frame -> camera_frame -> base_link (robot) -> odom -> map (world).

T_base<-cam (and T_cam<-opt): static mounting transform (fixed by hardware placement).
T_odom<-base(t): dynamic transform updated over time from wheel odometry / IMU.
T_map<-odom(t): dynamic localization/SLAM correction removing odometry drift. Chained: p_world = T_map<-odom * T_odom<-base * T_base<-cam * T_cam<-opt * p_opt.

## P2
full planar hand pose (x, y, φ):

x = L1*cos(θ1) + L2*cos(θ1 + θ2)
y = L1*sin(θ1) + L2*sin(θ1 + θ2)
φ = wrap(θ1 + θ2) normalized to (-180, 180] 

## P3
assumptions: wheel separation b, no slip, midpoint heading θ + Δθ/2.

distance per tick: s_tick = 2*pi*r / N
wheel displacements: dL = nL * s_tick, dR = nR * s_tick
robot motion: d = (dR + dL) / 2, Δθ = (dR - dL) / b
pose change: Δx = d * cos(θ + Δθ/2), Δy = d * sin(θ + Δθ/2), Δθ = (dR - dL) / b.

## P4

feedback loop: v_ref (0.20 m/s) -> (+) -[e = +0.03 m/s]-> [Controller: u += Kp*e] -> [Motor] -> v_actual (0.17 m/s) -> [Encoder] -> (-)

error e = 0.20 - 0.17 = +0.03 m/s causes the controller to increase PWM duty cycle proportionally (Kp*e).
if the correction gain Kp is too strong, speed overshoots above 0.20 m/s, then over-corrects below 0.20 m/s, causing sustained oscillation or instability.