# Projet-S5
This markdown file will be used as a log book to document results of calculations and administrative decisions made with the team.

## Administrative decisions


## Calculations
### Maximum acceleration
$$l=0.02\ m$$
$$h=0.0015\ m$$
$$d=\sqrt{l^2+h^2}=\sqrt{0.02^2+0.0015^2}=0.020056171\ m$$
$$\Rightarrow mgh=d\cdot ma_{max}$$
$$\Rightarrow gh=d\cdot a_{max}$$
$$\Rightarrow a_{max}=\dfrac{gh}{d}$$
$$\Rightarrow a_{max}=\dfrac{9.81\cdot0.0015}{0.020056171}=0.733689396\ m/s^2$$
### Maximum speed
Stop distance $d_s$ (value is variable, precision should be $\pm\ 30\ mm$ which means that $d_s$ will be offset to the precision of the sensor).
Finding $v_{max}$ depending on the value of $d_s$.
Considering $a_{max}=0.733689396\ m/s^2$ :

$$v_f^2=v_i^2+2a_{max}d_s$$

$$\Rightarrow v_{max}=\sqrt{2a_{max}d_s}$$

(In this equation we consider the acceleration positive to save on operations, even if it's a deceleration. This clarification eliminates complex numbers.)
Then, since the sensor needs to signal when to start decelerating we need to find the correct detection distance which would be $2d_s$ (ex.: if $d_s=0.3\ m$, then trigger detection at $0.6\ m$ to decelerate for $0.3\ m$ and get $0.3\ m$ in front of the obstacle).
