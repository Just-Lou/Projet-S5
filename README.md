# Logbook
This markdown file will be used as a log book to document results of calculations and administrative decisions made with the team.

## Administrative decisions


## Calculations
### Maximum acceleration
*Calculated by team (17-09-2026). Approved by team (17-09-2026)*

$$l=0.02\ m$$

$$h=0.0015\ m$$

$$d=\sqrt{l^2+h^2}=\sqrt{0.02^2+0.0015^2}=0.020056171\ m$$

$$\Rightarrow mgh=d\cdot ma_{max}$$

$$\Rightarrow gh=d\cdot a_{max}$$

$$\Rightarrow a_{max}=\dfrac{gh}{d}$$

$$\Rightarrow a_{max}=\dfrac{9.81\cdot0.0015}{0.020056171}=0.733689396\ m/s^2$$

### Maximum speed
*Calculated by Louis-Antoine (03-11-2026). Approved by Jovanny (05-11-2026)*
Stop distance $d_s$ (value is variable, precision should be $\pm\ 30\ mm$ which means that $d_s$ will be offset to the precision of the sensor).
Finding $v_{max}$ depending on the value of $d_s$.
Considering $a_{max}=0.733689396\ m/s^2$ :

$$v_f^2=v_i^2+2a_{max}d_s$$

$$\Rightarrow v_{max}=\sqrt{2a_{max}d_s}$$
$$\dfrac{v^2}{2d_s}=a_{max}$$

(In this equation we consider the acceleration positive to save on operations, even if it's a deceleration. This clarification eliminates complex numbers.)
Then, since the sensor needs to signal when to start decelerating we need to find the correct detection distance which would be $2d_s$ (ex.: if $d_s=0.3\ m$, then trigger detection at $0.6\ m$ to decelerate for $0.3\ m$ and get $0.3\ m$ in front of the obstacle).
### Obstacle avoidance
*Calculated by Louis-Antoine (06-11-2026)*
- Distance from obstacle : $d_s=???$
- Width of the car : $w=0.145\ m$
- Turn radius : $r_t=0.9(d_s+0.194817)?$
- Wheelbase : $d_w=0.148411\ m$
- Tire width : $w_t=0.027\ m$
- Turn angle : $\theta$

$$r_t=\dfrac{d_w}{\sin(\theta)}+0.5w_t$$

$$\theta=\arcsin\bigg(\dfrac{d_w}{r_t-0.5w_t}\bigg)$$

$$\theta=\arcsin\bigg(\dfrac{0.148411}{r_t-0.0135}\bigg),\text{ for }0.0135<r_t<d_s$$
## Filters
- Sample frequency : $F_e=\dfrac{1}{T}$
### Filter #1 (moving average)
*Calculated by Louis-Antoine (05-11-2026)*
- Order : $N=???$
- Gain : $G=1$
- Coefficients : $b_k=\dfrac{1}{N}$

$$y[n]=\sum_{k=0}^{N-1} b[k]x[n-k]$$

$$\Rightarrow y[n]=\sum_{k=0}^{N-1}b_kx[n-k]$$
### Filter #2 (median)
*Calculated by Louis-Antoine (05-11-2026)*
- Number of samples in window : $N=???$

$$y[n]=\text{ordered}(x[n,n+N])\bigg[\dfrac{N}{2}\bigg], \text{ if N is even}$$

$$y[n]=\dfrac{x[n,n+N]_{ord}[N//2]+\text{ordered}(x[n,n+N])[(N//2)+1]}{2}, \text{ if N is odd}$$
### Filter #3 (Kalman)
https://kalmanfilter.net/kalman1d.html (documentation for 1 dimensionnal array Kalman filter)
