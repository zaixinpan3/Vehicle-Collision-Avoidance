# Predictive collision avoidance with ellipsoidal estimation and feedback at every step

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego prediction uses the forward-rolling domain $v_x>0$. The observer bounds target motion and estimates a nominal trajectory on positive-speed arcs.

Use planar column vectors with $\langle n,z\rangle=n^\top z$ and
$|z|=\|z\|_2$. Put $e_x=(1,0)^\top$, $e_y=(0,1)^\top$ and

$$
 J=\begin{bmatrix}0&-1\\1&0\end{bmatrix},\qquad
 R(\alpha)=\cos\alpha\, I_2+\sin\alpha\,J,\qquad
 e(\alpha)=R(\alpha)e_x .
$$

The quarter turn satisfies $J^\top=-J$ and $J^2=-I_2$.
Write $R_E=R(\psi_E)$ for the rotation from ego to inertial
axes and $s_E=e(\psi_E)$ for its first column. The inverse
map is $R_E^\top$. Write $[x]_+=\max(x,0)$. Time is continuous.

With $p=p_E$ and $\psi=\psi_E$, the ego pose is $(p,R_E)\in SE(2)$.
Its body motion is $\nu_E=(v,r)$, with velocity $v=(v_x,v_y)^\top$
and yaw rate $r$. Steering and longitudinal input $u=(\delta,\beta_r)$
drive the single-track model

$$
 \dot\nu_E=f^\vartheta(\nu_E,u),\qquad \dot p=R_Ev,\qquad
 \dot R_E=rJR_E,\qquad \dot\psi_E=r.
$$

For fixed parameters $\vartheta$ and wheel-frame forces
$F_i=(F_{x,i},F_{y,i})^\top$ the force and moment balances are

$$
 m(\dot v+rJv)=R(\delta)F_f+F_r-F_d(v_x)e_x,\qquad
 I_z\dot r=l_f e_y^\top R(\delta)F_f-l_r F_{y,r}.
$$

Admissible inputs respect the actuator constraints and yield unique trajectories in the physical domain. Any actuator state enters the joint state. For axle $i\in\{f,r\}$, let $\mu_i,F_{z,i},C_i>0$ be friction coefficient, normal load and cornering stiffness. The modified Fiala law with $|\beta_r|\le1$ is

$$
\begin{aligned}
 F_{x,i}&=\beta_r\mu_i F_{z,i},\qquad D_i=\mu_i F_{z,i}\sqrt{1-\beta_r^2},\\
 \alpha_f&=\arctan((v_y+l_f r)/v_x)-\delta,\qquad
 \alpha_r=\arctan((v_y-l_r r)/v_x),\\
 q_i&=\min\{C_i|\tan\alpha_i|/(3D_i),1\},\qquad
 F_{y,i}=-D_i\operatorname{sgn}(\alpha_i)[1-(1-q_i)^3] .
\end{aligned}
$$

The last row applies at positive lateral capacity. At $D_i=0$ set $F_{y,i}=0$.

Let $p_T,V,\gamma,A,\kappa$ denote target position, speed, course, tangential acceleration and curvature. For known rear reference distance $l_T$ and constant sideslip $|\beta|<\pi/2$, $\kappa=\sin\beta/l_T$ and body rotation is $R_T=R(\psi_T)$ with $\psi_T=\gamma-\beta$. The moving target obeys
$$
 \dot p_T=V e(\gamma),\qquad \dot V=A,\qquad \dot\gamma=\kappa V,\qquad
 \dot A=\dot\kappa=0. \tag{1}
$$
Require $V>0$ throughout each modeled interval. Deceleration is admissible on a finite interval of length $H$ if $V(0)+AH>0$. A terminal model must cover the true continuation and preserve positive speed for the entire tail. Extending (1) indefinitely with unchanged acceleration requires $A\ge0$. A physical encounter guarantee lasts while the model covers the true target. Let $s(h)=V(0)h+Ah^2/2$. Integrating $dp_T/ds=e(\gamma+\kappa s)$ up to this arc length gives the exact world-frame flow
$$
 p_T(h)=p_T(0)+s(h)\operatorname{sinc}(\kappa s(h)/2)\,e(\gamma+\kappa s(h)/2),\qquad
 \psi_T(h)=\gamma+\kappa s(h)-\beta ,
$$
where $\operatorname{sinc}(x)=\sin(x)/x$ by continuous extension at zero. Conditional on the joint state, this flow is independent of the ego input.

### Relative motion in the measured coordinates

Put $\rho=R_E^\top (p_T-p)$ and $R_{ET}=R_E^\top R_T$. The measured target quantity is $\rho$.

Let $q=R_E^\top \dot p_T$, $s_B=R_E^\top \ddot p_T$, $d_B=q/V$, $\Omega=\kappa V$, and write $\nabla_r z=\dot z+rJz$ for differentiation of a world vector expressed in rotating ego axes. Then $s_B=A d_B+V\Omega Jd_B$ and $\nabla_r d_B=\Omega Jd_B$. Since $\dot\Omega=\kappa A$, differentiation gives the nonlinear relative motion model (NRMM).
$$
 \nabla_r\rho=q-v,\qquad \nabla_r q=s_B,\qquad
 \nabla_r s_B=-\Omega^2q+3A\Omega Jd_B. \tag{2}
$$
Conversely, for $V=\|q\|>0$ recover $A=d_B^\top s_B$, $N=(Jd_B)^\top s_B$, $\Omega=N/V$ and $\kappa=N/V^2$. Along (2), $\dot V=A$, $\dot A=\Omega N-\Omega^2 V=0$ and $\dot N=-A\Omega+3A\Omega=2A\Omega$, hence $\dot\kappa=0$. The physical body yaw is $\psi_T=\psi+\operatorname{atan2}(q_y,q_x)-\arcsin(l_T\kappa)$ modulo $2\pi$. Substitution recovers (1), the same relative-position output and the same four body corners for every admissible ego input. These maps give a bijection of moving trajectories on $|l_T\kappa|<1$.

## 2. Continuous-time ellipsoidal observers

The recursive bounds build on bounded-error estimation by
[Schweppe](https://ntrs.nasa.gov/citations/19680047323) and
[Bertsekas and Rhodes](https://faculty.engineering.asu.edu/bertsekas/wp-content/uploads/sites/129/2020/03/RecursiveStateEstimation.pdf).
[Polyak and Topunov](https://skoge.folk.ntnu.no/prost/proceedings/ifac2008/data/papers/0842.pdf)
use LMIs for filtering with invariant error ellipsoids.
[Köhler, Müller and Allgöwer](https://arxiv.org/abs/2105.03427)
use online estimation bounds in output-feedback predictive control.
In Sections 2 and 3 write $w$ for the target velocity $q$ of (2),
$d=d_B$, $a_C=s_B$, and use $q$ for the ego heading phasor.
Subscript $C$ denotes the target denoted by $T$ in Section 1.
$\nabla_r\rho=w-v$ and $\nabla_r d=\kappa VJd$ follow from (2).

At the current time $t$ let $z$ contain the ego and target states, persistent parameters, actuator state and any sensor bias $\eta$. The current joint physical domain imposes $V>0$, $|l_T\kappa|<1$ and $\beta=\arcsin(l_T\kappa)$. Relative position, ego position, yaw rate and body-frame inertial acceleration obey
$$
 \begin{aligned}
 y_\rho&=R_{E,z}^\top(p_{T,z}-p_z)+\eta_\rho+n_\rho,&
 y_p&=p_z+\eta_p+n_p,\\
 y_r&=r_z+\eta_r+n_r,&
 y_a&=\dot v_z+r_zJv_z+\eta_a+n_a .
 \end{aligned}
$$
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. Assume locally bounded, measurable signals with error bounds almost everywhere. For reconstructed signals include inter-reading, hold, delay and bias errors throughout the observation interval. Accuracy at isolated instants alone is insufficient. The compensated relative position is $\rho_m=y_\rho-\hat\eta_\rho$. Its residual $e_\rho=\rho_m-\rho=(\eta_\rho-\hat\eta_\rho)+n_\rho$ has bound $\|e_\rho\|\le\epsilon_\rho$, for example the sum of the bias-compensation and noise bounds. The sensor-frame bias persists throughout the encounter. With $w_E=R_Ev$ the inertial ego velocity, define $p_m,a_m,r_m$ by subtracting the corresponding bias estimates from $y_p,y_a,y_r$. Assume $|p_m-p|\le\epsilon_p$, $|a_m-(\dot v+rJv)|\le\epsilon_a$ and $|r_m-r|\le\epsilon_r$.

**Implementation scope.** The theory below uses continuous injection.
The MATLAB ellipsoid path retains its own sampled estimator, gain tables
and endpoint innovation tests. Its heading estimator is unchanged.
The controller arc construction below belongs to the theory.
Its discrete bounds require their own
justification. Sampling the continuous estimates at control decisions
does not establish equivalence of the two estimators. Both require valid
sensor contracts, covering arithmetic, admissible commands, joint
successor images and an executable terminal law.

### A Physical Integration Chain

Identify a plane with $\mathbb C$, so $J$ acts by multiplication
by $\mathrm i$ and $^*$ denotes conjugate transpose. Write
$s=w-v$, $a_C=\nabla_r w$ and $j_C=\nabla_r a_C$.
Since $\nabla_r v=a_E$, (2) gives

$$
 X=(\rho,s,a_C)^\top,\qquad
 \boxed{\nabla_r X=NX+(0,-a_E,j_C)^\top,}
$$

where $N_{12}=N_{23}=1$ and all other entries vanish.
The second component is the inertial velocity difference
expressed in ego axes. Choosing target acceleration for the
third component avoids differentiating either IMU signal.

Abbreviate $(V_C,A_C,\kappa_C)$ by $(V,A,\kappa)$.
Differentiating $Vd$ twice using $\nabla_r d=\mathrm i\kappa Vd$ gives

$$
 a_C=(A+\mathrm i\kappa V^2)d,\quad
 j_C=(-\kappa^2V^3+3\mathrm i\kappa VA)d .
$$

For $V\le\bar V$, $|A|\le\bar A$, $|\kappa|\le\bar\kappa$ on
the entire interval, set $\Omega=\bar\kappa\bar V$. Orthogonality gives

$$
 \begin{aligned} |a_C|&\le L_C=\sqrt{\bar A^2+\Omega^2\bar V^2},\\
 |j_C|&\le J_m=\Omega\sqrt{\Omega^2\bar V^2+9\bar A^2}.\end{aligned}
$$

The same chain applies to absolutely continuous
target acceleration with independently supplied bounds.

### Continuous Output Injection

Use a fixed real column $K$ and $H_o=(1,0,0)$.
With $y=\rho_m$, define the innovation signal $\nu$ and
the relative observer by

$$
\boxed{\begin{aligned}
 \nu(t)&=y(t)-H_o\hat X(t),\\
 \nabla_{r_m}\hat X&=N\hat X+(0,-a_m,\hat j_C)^\top+K\nu .
\end{aligned}}
\tag{CT1}
$$

The basic choice $\hat j_C=0$ requires only IMU and
radar signals. Any causal jerk estimate with a certified
mismatch bound can be used. Write $e=X-\hat X$,
$v_o=y-H_o X$, $n_a=a_m-a_E$ and $n_r=r_m-r$.
Almost everywhere,

$$
\begin{aligned}
 \nabla_{r_m}e&=Ne+\xi-K\nu,\qquad \nu=H_o e+v_o,\\
 \xi&=\mathrm i n_r X+(0,n_a,j_C-\hat j_C)^\top.
\end{aligned}
\tag{CT2}
$$

For $|\rho|\le D$, $|s|\le U$ and $|j_C-\hat j_C|\le B$,
the component magnitudes of $\xi$ are bounded by

$$
 b=(\epsilon_r D,\ \epsilon_a+\epsilon_r U,\ B+\epsilon_r L_C)^\top .
$$

Use $B=J_m$ for the basic choice. The bounds may vary
causally. For example, use the norms of the position and
velocity estimates plus their certified radii, capped
by independently valid physical limits.

Choose uniform channel limits $\bar b_j$ over the operating
region. Keep the active columns $\bar b_j E_j$ of $G$,
where $E_j$ is coordinate vector $j$. Then

$$
 \xi=Gd,\qquad |d_j|\le\delta_j(t)=b_j(t)/\bar b_j\le1 .
\tag{CT3}
$$

An omitted channel must vanish. If a local estimate is unavailable, use the
verified global limit. An invalid limit voids the certificate. These channel bounds allow correlated errors.

### Continuous-Time Invariant Ellipsoid Synthesis

For $W=W^\top\succ0$ real, put $V=e^*We$. The planar
metric is $W\otimes I_2$. The common rotation contributes
$2\Re(-\mathrm i r_m e^*We)=0$ to $\dot V$. Thus a
single real metric covers arbitrary measured yaw histories.
The gyro error remains in (CT2).

Fix a decay rate $\alpha>0$ in inverse seconds. For
$|v_o|\le\epsilon$ with $\epsilon>0$, choose positive rates
$\beta_j,\gamma$ such that $\sum_j\beta_j+\gamma=\alpha$.
Let $D_\beta=\operatorname{diag}(\beta_j)$ and
$\chi=\gamma/\epsilon^2$. Solve the LMI

$$
\boxed{\begin{aligned}
 A_W&=N^\top W+WN+\alpha W-\chi H_o^\top H_o,\\
 0&\succeq\begin{bmatrix}A_W&WG\\G^\top W&-D_\beta\end{bmatrix}.
\end{aligned}}
\tag{CT4}
$$

For radar use $\epsilon=\epsilon_\rho$. Set

$$
 P_\infty=W^{-1},\qquad K=\chi P_\infty H_o^\top .
\tag{CT5}
$$

Feasibility follows from observability of the integration
chain. Choose $L$ so $A=N+\alpha I/2-LH_o$ is Hurwitz.
Let $Y\succ0$ solve

$$
 AY+YA^\top=-I-GD_\beta^{-1}G^\top-LL^\top/\chi .
$$

For $W=Y^{-1}$ the Schur complement of the process
block, congruenced by $Y$, equals

$$
 -I-\chi(YH_o^\top-L/\chi)(YH_o^\top-L/\chi)^\top\prec0 .
$$

With no process channels omit the corresponding blocks.
This construction supplies a feasible metric before
directional optimization.

The design can minimize the largest squared support
radius in prescribed safety rows $l_j$ by minimizing $t$
subject to (CT4) and

$$
 \begin{bmatrix}t&l_j\\l_j^\top&W\end{bmatrix}\succeq0
 \quad\text{for each }j .
$$

Indeed the Schur complement gives $l_jP_\infty l_j^\top\le t$.
We use the position, lookahead and normalized moment
rows defined in Section 3. The controller
specifies the rows independently of the observer flow.

### Innovation Dissipation and Coverage

Let $a$ denote admission. An initial error shape $P_0\succ0$
is covered by $\tau_0 P_\infty$ for
$\tau_0\ge\lambda_{\max}(P_0^{1/2}WP_0^{1/2})$.
For $n$ component bounds $r_j>0$ one can use
$P_0=n\operatorname{diag}(r_j^2)$ by summing the normalized
squared errors. Choose strict initial slack for a positive
radius at every finite time.

**Continuous coverage.**
Assume the channel and sensor bounds, (CT4)
and $V(a)<\tau_0$. Then

$$
 \dot V+\alpha V+\chi|\nu|^2
 \le\sum_j\beta_j|d_j|^2+\chi|v_o|^2
\tag{CT6}
$$

almost everywhere. Evolve the scalar

$$
\boxed{\begin{aligned}
 \omega(t)&=\gamma+\sum_j\beta_j\delta_j(t)^2,\\
 \dot\tau&=-\alpha\tau+\omega(t)-\chi|\nu(t)|^2,\qquad
 \tau(a)=\tau_0 .
\end{aligned}}
\tag{CT7}
$$

For all $t\ge a$ in the observation interval, $V(t)<\tau(t)$ and the output
shape is $P(t)=\tau(t)P_\infty$.

**Proof.**
Evaluate (CT4) on $(e,d)$ and use
$WK=\chi H_o^\top$. The process and drift terms in
$\dot V+\alpha V$ are bounded by
$\sum_j\beta_j|d_j|^2+\chi|H_o e|^2$. Injection adds
$-2\chi\Re((H_o e)^*\nu)$. Since

$$
 |H_o e|^2-2\Re((H_o e)^*\nu)=|v_o|^2-|\nu|^2,
$$

this gives (CT6). Subtraction
from (CT7) yields
$\tau(t)-V(t)\ge e^{-\alpha(t-a)}(\tau_0-V(a))>0$.
$\square$

**Invariance and convergence.**
The unit error ellipsoid is robustly
positively invariant. With zero process and measurement
errors $\|e(t)\|_W\le e^{-\alpha(t-a)/2}\|e(a)\|_W$.
For $t\ge s\ge a$ the scalar satisfies

$$
\begin{aligned}
 \tau(t)&\le e^{-\alpha(t-s)}\tau(s)
       +\int_s^t e^{-\alpha(t-u)}\omega(u)\,du\\
 &\le 1+e^{-\alpha(t-s)}(\tau(s)-1).
\end{aligned}
\tag{CT8}
$$

**Proof.**
Integrate (CT6) with factor
$e^{\alpha t}$. If the forcing is bounded by $d_{\rm in}$, its contribution is at most
$d_{\rm in}(1-e^{-\alpha(t-a)})/\alpha$. Use respectively
$\alpha$ and zero for invariance and decay. Integrate
(CT7) and use $\omega\le\alpha$.
$\square$

If all reachable motions in a region give
$\omega\le\bar\omega<\alpha$, the integral is bounded by
$\bar\omega(1-e^{-\alpha(t-s)})/\alpha$ while the motion
stays there. An infinite stay gives
$\limsup_{t\to\infty}\tau(t)\le\bar\omega/\alpha$.

Consequently the observer shape satisfies

$$
 0\prec P(t)=\tau(t)P_\infty\preceq\max\{1,\tau_0\}P_\infty .
\tag{CT9}
$$

A nonpositive scale contradicts the coverage assumptions.
For any real row $l$, Cauchy--Schwarz gives
$|le|\le\sqrt{lP(t)l^\top}$. Thus
$R_j(t)=\sqrt{P_{jj}(t)}$ bounds component $j$.

### Ego Translation and Heading

[Hua](https://doi.org/10.1016/j.conengprac.2010.01.016) studies GPS velocity and inertial attitude estimation.
[Imsland et al.](https://doi.org/10.1016/j.automatica.2006.06.025) use nonlinear tire forces for vehicle velocity estimation.
Here the two directional constraints use GNSS position and the lateral force balance.
In this section $p_E=p$ and $b_E=w_E$.

Let $q=e^{\mathrm i\psi_E}$, $b_E=qv$ and $Z=(p_E,b_E)^\top$.
Then $\dot p_E=b_E$, $\dot b_E=qa_E$ and $\dot q=\mathrm i rq$.
We decompose the state into a GNSS term $z_E$, a rotated
IMU term $qU$ and a residual $e_E$,

$$
 \boxed{Z=z_E+qU+e_E .}
$$

Here the rates $\alpha,\gamma,\beta_j$ refer to the ego
design and may differ from the radar rates. Set $N_E=\begin{bmatrix}0&1\\0&0\end{bmatrix}$,
$H_E=(1,0)$, $B=(0,1)^\top$ and $F=N_E-K_EH_E$.
Run two parallel filters with the same $F$,

$$
\boxed{\begin{aligned}
 \dot z_E&=Fz_E+K_Ep_m,\qquad z_E=(z_p,z_b)^\top,\\
 \nabla_{r_m}U&=FU+Ba_m,\qquad U=(U_p,U_b)^\top .
\end{aligned}}
\tag{E1}
$$

Neither filter uses heading. Write $Y=p_m-z_p$ and
$n_p=p_m-p_E$. Subtracting the filter dynamics and using
$\frac{d}{dt}(qU)=FqU+Bqa_m-\mathrm i n_rqU$ gives

$$
\begin{aligned}
 \dot e_E&=Fe_E-K_En_p+\xi_E,\\
 \xi_E&=q(\mathrm i n_rU-Bn_a),\\
 Y&=qU_p+H_E e_E+n_p .
\end{aligned}
\tag{E2}
$$

Use (CT4) and (CT5) with
$N_E,H_E,\epsilon_p$ and the two channel bounds

$$
 b_p=\epsilon_r|U_p|,\qquad b_b=\epsilon_a+\epsilon_r|U_b|.
$$

Take $G_E=\operatorname{diag}(\bar b_p,\bar b_b)$ with
inactive channels removed. Denote the metric by $W_E$.
Set $P_E=W_E^{-1}$, $\chi=\gamma/\epsilon_p^2$
and $K_E=\chi P_EH_E^\top$. Verify the uniform channel
limits for this gain as in the ego bounds below.
Let $\omega_E$ use the corresponding local ratios in
(CT7). For $V_{\rm tr}=e_E^*W_Ee_E$ the proof of
continuous coverage gives

$$
 \dot V_{\rm tr}+\alpha V_{\rm tr}\le\omega_E-\chi|Y-qU_p|^2 .
\tag{E3}
$$

The residual here involves the true heading. When $U_p$
vanishes, the position equation alone gives no instantaneous
heading information. A second direction $q_F$ with
$|q-q_F|\le d_F$ follows from the tire forces under the
conditions of the ego bounds below. Choose a bounded
measurable weight $k_F\ge0$, for example
$\bar k_F[1-d_F^2/d_0^2]_+$ with $d_0>0$. Set $k_F=0$
and omit the tire terms whenever that bound is unavailable.

Use one complex state and one real scalar. Put
$S_\psi=|c_\psi|$, $\rho_r=\sqrt{\alpha^2+\epsilon_r^2}$ and run

$$
\boxed{\begin{aligned}
 \dot c_\psi&=(-2\alpha+\mathrm i r_m)c_\psi
             +\chi\overline{U_p}Y+k_Fq_F,\\
 \dot s_\psi&=-\alpha s_\psi+\omega_E+2\rho_r S_\psi\\
   &\quad-\chi(|Y|^2+|U_p|^2)+k_F(d_F^2-2),\\
 \tau_E&=s_\psi+2S_\psi .
\end{aligned}}
\tag{E4}
$$

For $S_\psi>0$ use $q_c=c_\psi/S_\psi$ and
$\psi_c=\arg c_\psi$. At zero use any unit center
with the entire circle as its uncertainty set. Define

$$
 \hat Z=z_E+q_cU,\qquad \hat v_c=\bar q_c z_b+U_b .
\tag{E5}
$$

In particular $\hat p_E=z_p+q_cU_p$. For $S_\psi>0$,
taking the angular component of (E4) gives

$$
 S_\psi(\dot\psi_c-r_m)
 =\chi\Im\{\overline{q_c U_p}(p_m-\hat p_E)\}
 +k_F\Im(\bar q_c q_F).
$$

For exact gyro and ideal regressions $Y=qU_p$ and
$q_F=q$ whenever used, put $w_\psi=\bar q c_\psi$.
Then $\dot w_\psi=-2\alpha w_\psi+\chi|U_p|^2+k_F$.
For $c_\psi(t_0)=0$,

$$
 w_\psi(t)=\int_{t_0}^t e^{-2\alpha(t-u)}
             (\chi|U_p(u)|^2+k_F(u))\,du .
$$

Whenever this integral is positive, $q_c=q$ without an
initial heading guess. Exact sensors alone need not give
the ideal regressions during filter transients.

**Joint ego coverage.**
Under the preceding bounds, the joint inequality

$$
 \boxed{\mathcal V_E=V_{\rm tr}+S_\psi|q-q_c|^2<\tau_E .}
\tag{E6}
$$

holds throughout observation, including at zeros of
$c_\psi$, provided it holds at $t_0$.

**Proof.**
Set $D=V_{\rm tr}-2\Re(\bar q c_\psi)=\mathcal V_E-2S_\psi$.
Differentiation uses only the unnormalized state,

$$
 \tfrac{d}{dt}(\bar q c_\psi)=
 (-2\alpha+\mathrm i n_r)\bar q c_\psi
 +\bar q(\chi\overline{U_p}Y+k_Fq_F).
$$

In $\dot D+\alpha D$, the mixed term from
$-\chi|Y-qU_p|^2$ in (E3) cancels the term
$-2\chi\Re(\bar q\overline{U_p}Y)$. The gyro and tire
contributions satisfy

$$
\begin{aligned}
 2\Re((\alpha-\mathrm i n_r)\bar q c_\psi)&\le2\rho_r S_\psi,\\
 -2k_F\Re(\bar q q_F)&\le k_F(d_F^2-2).
\end{aligned}
$$

Thus $\dot D+\alpha D\le\dot s_\psi+\alpha s_\psi$.
The initial strict gap persists by integration.
$\square$

For $S_\psi>0$ put $r_q=\min\{2,\sqrt{\tau_E/S_\psi}\}$,
and otherwise put $r_q=2$. The angle error modulo $2\pi$
is at most $2\arcsin(r_q/2)$. Let $R_j^0$ bound the
components of $e_E$ independently of heading as in
the ego bounds below. For each output use the corresponding
column of

$$
 \begin{array}{c|ccc}
 \text{output}&p_E&b_E&v\\ \hline
 j&1&2&2\\
 L&|U_p|&|U_b|&|z_b|
 \end{array}
$$

to bound its error by

$$
 \min\left\{R_j^0+Lr_q,\
 \sqrt{\tau_E\big((P_E)_{jj}+L^2/S_\psi\big)}\right\}.
\tag{E7}
$$

Omit the second term at zero. Indeed
$v-\hat v_c=(\bar q-\bar q_c)z_b+\bar q(e_E)_2$.
For all three outputs apply the triangle inequality,
then Cauchy--Schwarz to $\sqrt{V_{\rm tr}}$ and
$\sqrt{S_\psi}|q-q_c|$ using (E6).
Denote the bound about $\hat v_c$ by $R_{v,c}$.

#### Ego Observer Bounds and Initialization

Use the notation and rates of the preceding ego observer.

##### Initialization Without Heading or Speed

On a preparation interval $[0,T_b]$ with $T_b>0$, require
GNSS bounds also at both endpoints. At $t_0=T_b$ set

$$
\begin{aligned}
 z_p&=p_m(T_b),\qquad z_b=(p_m(T_b)-p_m(0))/T_b,\\
 U_p&=0,\qquad U_b=T_b^{-1}\int_0^{T_b}
 t e^{-\mathrm i\int_t^{T_b}r_m(u)\,du}a_m(t)\,dt .
\end{aligned}
$$

Integration by parts gives $T_b b_E(T_b)=p_E(T_b)-p_E(0)
+\int_0^{T_b}tq(t)a_E(t)\,dt$. Relative to $q(T_b)$,
the gyro rotation error in chord length is at most
$(T_b-t)\epsilon_r$. Thus for $|a_m|\le A_m$,

$$
\begin{aligned}
 |(e_E)_1|&\le r_1=\epsilon_p,\\
 |(e_E)_2|&\le r_2=2\epsilon_p/T_b+
 T_b\epsilon_a/2+T_b^2 A_m\epsilon_r/6 .
\end{aligned}
$$

Choose $\bar V_0=\sum_{i,j}|(W_E)_{ij}|r_i r_j$,
$c_\psi(t_0)=0$ and $s_\psi(t_0)>\bar V_0$. These data
cover every initial heading. The certificate starts at
$t_0$. Earlier control requires its own valid prior.

##### Channel Limits and Translation Bounds

For fixed trial channel limits, the ego LMI implies
$F^\top W_E+W_EF\preceq-\alpha W_E$, so $F$ is Hurwitz.
The gyro acts by a common rotation. With
$C_F=\sqrt{\lambda_{\max}(W_E)/\lambda_{\min}(W_E)}$,
variation of constants gives

$$
 \|U(t)\|\le C_F\max\{\|U(t_0)\|,2A_m/\alpha\}.
$$

Here $\|U(t_0)\|\le T_b A_m/2$ for the preceding start.
Verify that $b_p,b_b$ fit the trial limits for the resulting
gain using this bound or tighter component bounds. If
verification fails, revise the limits and repeat synthesis.
LMI feasibility for prescribed limits alone does not
establish consistency. Dropping the residual in
(E3) and using $\omega_E\le\alpha$ gives

$$
 R_j^0=\sqrt{(P_E)_{jj}
 [1+e^{-\alpha(t-t_0)}(\bar V_0-1)]}
$$

whenever $V_{\rm tr}(t_0)\le\bar V_0$.

##### A Direction From Tire Forces

Let $\bar r=|r_m|+\epsilon_r$ and
$\bar v_x=|z_b|+|U_b|+R_2^0$. Use the applied steering
angle $|\delta|<\pi/2$ and an upper bound $\bar F_{x,f}$
on the magnitude of the front longitudinal force. The
lateral balance in Section 1 gives

$$
 |F_{y,f}\cos\delta+F_{y,r}|
 \le F_*=m(|a_{m,y}|+\epsilon_a)+\bar F_{x,f}|\sin\delta|.
$$

Require $D_r\ge D_->F_*$ and $C_r\ge C_->0$. Put

$$
\begin{aligned}
 s_r&=\frac{3D_-}{C_-}\big[1-(1-F_*/D_-)^{1/3}\big],\\
 V_y&=\max\{l_f\bar r+\bar v_x|\tan\delta|,
                    l_r\bar r+\bar v_xs_r\}.
\end{aligned}
\tag{E8}
$$

Then $|v_y|\le V_y$. Indeed, above both
$l_f\bar r+\bar v_x|\tan\delta|$ and $l_r\bar r$ in
magnitude, both slips have the sign of $v_y$. The lateral
forces cannot cancel, so $|F_{y,r}|\le F_*$. At fixed
$|\tan\alpha_r|$ the force magnitude increases weakly
with stiffness and capacity. On the unsaturated branch
its capacity derivative is $x^2(3-2x)$ for
$x=C_r|\tan\alpha_r|/(3D_r)$, and on the saturated
branch it is one. Inverting the lower force curve yields
$|\tan\alpha_r|\le s_r$, giving the second bound in
(E8). Below either threshold the maximum
already suffices. For uncertain actuators and tires use
bounds valid over all compatible realizations.

From $v=\bar q z_b+U_b+\bar q(e_E)_2$, put

$$
 H_y=V_y+|\Im U_b|+R_2^0,\qquad H_x=|\Re U_b|+R_2^0 .
$$

Then $|\Im(\bar q z_b)|\le H_y$ and
$\Re(\bar q z_b)>-H_x$ by $v_x>0$.
If $|z_b|^2>H_x^2+H_y^2$, its real part must be positive.
Consequently

$$
 q_F=z_b/|z_b|,\qquad
 |q-q_F|\le d_F=2\sin\big(\tfrac12\arcsin(H_y/|z_b|)\big).
$$

For any failed premise disable this term. In exact straight
cruise with $\delta=r=a_{E,y}=0$ and positive rear capacity,
the force argument yields $V_y=0$ with exact sensor bounds.
This conclusion uses no prior assumption of zero sideslip.

##### A Signal Condition for Heading Accuracy

Define the observable quantities

$$
\begin{aligned}
 A_\psi&=\tfrac{\chi}{2}(|Y|^2+|U_p|^2)+k_F,\\
 N_\psi&=\omega_E+k_Fd_F^2,\qquad d_r=2(\rho_r-\alpha),\\
 L_\psi&=\chi|Y-q_cU_p|^2+k_F|q_c-q_F|^2 .
\end{aligned}
$$

Omit inactive tire terms. Taking the radial component
of (E4) and using $\tau_E=s_\psi+2S_\psi$
gives almost everywhere

$$
\begin{aligned}
 \dot S_\psi+2\alpha S_\psi&=A_\psi-L_\psi/2,\\
 \dot\tau_E+\alpha\tau_E&=N_\psi+d_r S_\psi-L_\psi .
\end{aligned}
\tag{E9}
$$

Indeed $\dot S_\psi=\Re(\bar q_c\dot c_\psi)$ for $S_\psi>0$.
On its zero set both $\dot c_\psi$ and $\dot S_\psi$
vanish almost everywhere, so these identities still hold.

For analysis only, initialize $(J_\psi,B_\psi)$ at
$(S_\psi(t_0),\tau_E(t_0))$ and let

$$
 \dot J_\psi=-2\alpha J_\psi+A_\psi,\qquad
 \dot B_\psi=-\alpha B_\psi+N_\psi+d_rJ_\psi .
$$

Then $D_\psi=J_\psi-S_\psi$ starts at zero and satisfies
$\dot D_\psi+2\alpha D_\psi=L_\psi/2\ge0$.
In particular $D_\psi\ge0$. The common residual cancels,

$$
 \left(\tfrac{d}{dt}+\alpha\right)(\tau_E+2D_\psi)
 =N_\psi+d_rJ_\psi-2\rho_rD_\psi .
$$

Thus $\tau_E+2D_\psi\le B_\psi$. When $B_\psi<2J_\psi$,
we have $S_\psi\ge J_\psi-B_\psi/2>0$ and

$$
 r_q^2\le\frac{B_\psi-2D_\psi}{J_\psi-D_\psi}
 \le\frac{B_\psi}{J_\psi}.
\tag{E10}
$$

The last inequality uses $D_\psi(2J_\psi-B_\psi)\ge0$.

For bounded IMU signals, $U$ and the translation error
are bounded, hence so is $Y$. With bounded $k_F$ we may
take $A_\psi\le A_+$ and $N_\psi\le N_+$. Comparison gives
$\limsup J_\psi\le A_+/(2\alpha)$ and
$\limsup \tau_E\le\limsup B_\psi\le (N_++d_r A_+/(2\alpha))/\alpha$.
If also $A_\psi\ge A_->0$ eventually, then
$\liminf J_\psi\ge A_-/(2\alpha)$. Thus when the right
side below is strictly less than two,
$B_\psi<2J_\psi$ eventually and

$$
 \limsup_{t\to\infty} r_q^2(t)
 \le \frac{2N_++(d_r/\alpha)A_+}{A_-}.
\tag{E11}
$$

This sufficient test uses signal bounds. It does not assume
a lower bound on the internal magnitude $S_\psi$.
During weak excitation the controller can still use
the heading growth bound (H2) in Section 3 without this test.

### Target Motion Recovery

Let $(\hat v,R_v)$ be a certified body velocity pair,
such as $(\hat v_c,R_{v,c})$. Write $R_a$ for the target
acceleration radius. Set $\hat w=\hat v+\hat s$, $R_w=R_v+R_s$, $\hat V=|\hat w|$.
Only if $V_-=\hat V-R_w>0$ use

$$
 z_c=a_C/w=A/V+\mathrm i\kappa V=\sigma+\mathrm i\omega .
$$

Hats denote evaluation at the estimates. The tangent from
zero to the velocity disk gives a course half-angle
$\eta_d=\arcsin(R_w/\hat V)$. Subtract the ratios over
the true denominator and use $A=\Re(\bar d a_C)$ to obtain

$$
\begin{aligned}
 R_z&=(R_a+|\hat z_c|R_w)/V_-,\\
 R_\kappa&=(R_z+|\hat\kappa|R_w)/V_-,\\
 R_A&=R_a+2|\hat a_C|\sin(\eta_d/2).
\end{aligned}
$$

Here $\hat\kappa=\hat\omega/\hat V$, $\hat A=\hat V\hat\sigma$.
Intersect curvature with its physical bounds before mapping by
$\arcsin(l_C\kappa)$ and subtracting this sideslip interval
from the course interval. Otherwise retain vector estimates
and the full admissible orientation range.

### Nonlinear Target Prediction

In axes fixed at the left endpoint set
$u_t=1+\sigma t$ and $\phi_t=\omega t(1+\sigma t/2)$.
Integration by arc length and differentiation give

$$
\begin{aligned}
 D(t)&=wt(1+\sigma t/2)e^{\mathrm i\phi_t/2}
                    \operatorname{sinc}(\phi_t/2),\\
 w_t&=wu_te^{\mathrm i\phi_t},\qquad
 a_t=w(\sigma+\mathrm i\omega u_t^2)e^{\mathrm i\phi_t}.
\end{aligned}
$$

Here $\operatorname{sinc}(x)=\sin(x)/x$ with value one at zero.
For prediction use left-end estimates
in these formulas. With frozen axes the nominal jerk
integral in the frozen-frame position identity is

$$
 \hat{\mathcal J}_C(t)=\hat D(t)-t\hat w-t^2\hat a_C/2 .
$$

Differentiation gives the jerk
$wu_t(-\omega^2u_t^2+3\mathrm i\sigma\omega)e^{\mathrm i\phi_t}$.
For the forecast horizon $H$, set $W_v=\hat V$,
$s_0=|\hat\sigma|$, $o=|\hat\omega|$ and define

$$
 f(b,s,o)=b(1+Hs)\{o^2(1+Hs)^2+3so\}.
$$

Expanding the amplitude difference and taking absolute
values bounds all terms containing at least one error
factor by the increment of $f$. The phase difference
follows by subtracting the two quadratic phases. Thus

$$
\begin{aligned}
 \delta&=\min\{2,HR_z+H^2((s_0+o)R_z+R_z^2)/2\},\\
 B_{\rm loc}&=f(W_v+R_w,s_0+R_z,o+R_z)\\
 &\quad-f(W_v,s_0,o)+\delta f(W_v,s_0,o),\\
 B_C&=\min\{J_m+f(W_v,s_0,o),B_{\rm loc}\}.
\end{aligned}
$$

Use this correction only with resolved speed and a
positive nominal speed over the forecast. Otherwise set
the nominal jerk to zero and use $B_C=J_m$.

## 3. Prediction in the current decision frame

### Heading Memory and Position Prediction

#### Retaining a heading arc

When $U_p=Y=0$ and $k_F=0$, $S_\psi$ decays at rate
$2\alpha$. With constant positive $\omega_E$, $\tau_E$
tends to $\omega_E/\alpha$. For positive initial $S_\psi$,
the uncapped chord bound then grows as $e^{\alpha t}$
even with an accurate gyro.
We retain a separate arc in the controller. This leaves
the continuous observer and its proof unchanged.

For a unit center $u$ and half-width $\theta\in[0,\pi]$ let

$$
 \mathcal A(u,\theta)=
 \{q\in\mathbb S^1:|\arg(\bar u q)|\le\theta\}.
$$

Initialize with $(q_g,\theta_g)=(1,\pi)$. Between decisions
propagate $\dot q_g=\mathrm i r_m q_g$. Increase the half-width
at rate $\epsilon_r$ up to $\pi$. At $t_k$ intersect

$$
\boxed{\begin{aligned}
 \mathcal Q_k&=\mathcal Q_J\cap\mathcal Q_G\cap\mathcal Q_F,\\
 \mathcal Q_J&=\mathcal A(q_c,\theta_J),\quad
 \theta_J=2\arcsin(r_q/2),\\
 \mathcal Q_G&=\mathcal A(q_g,\theta_g),\\
 \mathcal Q_F&=\mathcal A(q_F,\theta_F),\quad
 \theta_F=2\arcsin(d_F/2).
\end{aligned}}
\tag{H1}
$$

Set $\theta_F=\pi$ and $\mathcal Q_F=\mathbb S^1$ if the tire
test fails or pointwise sensor bounds are unavailable.
The same measurements may enter several bounds.
An empty intersection signals inconsistency and cannot
certify a new action.

Retain every connected component across the angle cut.
For a proper intersection take the complement of a
longest open gap as a shortest
covering arc $\mathcal A(\hat q_k,\theta_k)$. Indeed the
complement of any covering arc is a gap. Resolve ties
by the smallest center angle in $[0,2\pi)$ and keep the
propagated center for the full circle. Set
$(q_g^+,\theta_g^+)=(\hat q_k,\theta_k)$ for the next
hold. The covering arc can fill gaps, so retain the
current constraints when testing the joint state.

**Proposition (Heading growth).**
Given initial coverage and valid bounds, the retained arc
contains the true heading. For a control period $h$,

$$
\begin{aligned}
 \theta_{k+1}&\le\min\{\theta_{J,k+1},\theta_{F,k+1},
                           \theta_k+\epsilon_rh,\pi\},\\
 \theta_{k+j}&\le\min\{\pi,\theta_k+jh\epsilon_r\}.
\end{aligned}
\tag{H2}
$$

**Proof.**
The angular error relative to the transported center
changes by at most $\int|r-r_m|\,dt$ before wrapping.
The joint and tire bounds cover the same heading.
Each input arc covers their intersection, so a shortest
cover has half-width at most each input half-width.
Induction gives both claims.
$\square$

If every time window of length $T_w$ contains a decision
with $\min\{\theta_J,\theta_F\}\le\theta_*$, then after
the first window the half-width after each update and
between decisions never exceeds
$\min\{\pi,\theta_*+\epsilon_r T_w\}$. Apply the same
argument from the latest such decision, including the
elapsed fraction of the current hold.

#### Controller readout

Use $\hat\psi_{E,k}=\arg\hat q_k$ and
$\bar r_{q,k}=2\sin(\theta_k/2)$. Suppressing $k$, set

$$
\begin{aligned}
 \hat v&=\overline{\hat q}\,z_b+U_b,\\
 R_v&=\min\bigg\{R_2^0+|z_b|\bar r_q,\\
 &\quad\sqrt{\tau_E\big((P_E)_{22}+|z_b|^2/S_\psi\big)}
            +|z_b||\hat q-q_c|\bigg\}.
\end{aligned}
\tag{H3}
$$

The first bound follows from $v=\bar q z_b+U_b+\bar q(e_E)_2$.
The second translates the joint bound by the distance
between velocity centers. Omit it for $S_\psi=0$.
Use this pair for target recovery and the ego forecast.
The joint inequality remains centered at $q_c$.
For future decisions a valid chord envelope is

$$
 \bar r_{q,k+j\mid k}
 =2\sin\!\left(\tfrac12\min\{\pi,\theta_k+jh\epsilon_r\}\right).
\tag{H4}
$$

It bounds the error about each future branch's own center.
Any further tightening requires certified corrections
over the relevant successor family.

#### Projecting the joint error

The controller reads $\hat X_k=\hat X(t_k)$ and $P_k=P(t_k)$
without changing the observer. Below $\tau$ denotes
forecast time when used as the argument of a trajectory.
Freeze the axes at decision $t_k$ for this forecast only.
Write $p(\tau)=R_E(t_k)^\top(p_C-p_E)(t_k+\tau)$ and
use superscript $[k]$ for vectors in these axes.
Then $p(0)=\rho_k$, $\dot p(0)=s_k$ and
$\ddot p=a_C^{[k]}-a_E^{[k]}$. Integrating twice gives

$$
\begin{aligned}
 L(\tau)&=(1,\tau,\tau^2/2),\\
 p(\tau)&=L(\tau)X_k-\mathcal A_E(\tau,u)+\mathcal J_C(\tau),\\
 \mathcal A_E&=\int_0^\tau(\tau-t)a_E^{[k]}(t,u)\,dt,\\
 \mathcal J_C&=\int_0^\tau(\tau-t)^2j_C^{[k]}(t)/2\,dt .
\end{aligned}
$$

**Forecast disk.**
Compute $\hat p$ from the frozen-frame identity with estimated state
and nominal integrals. Suppose $B_E(t,u)$ and $B_C(t)$
bound the ego acceleration and target jerk errors in frozen
axes over the entire forecast. Then

$$
\boxed{\begin{aligned}
 |p-\hat p|&\le R_p=\sqrt{L P_k L^\top}+R_E+R_C,\\
 R_E&=\int_0^\tau(\tau-t)B_E(t,u)\,dt,\\
 R_C&=\int_0^\tau(\tau-t)^2 B_C(t)/2\,dt .
\end{aligned}}
$$

Here $R_E$ denotes a scalar radius in this formula.

**Proof.**
The projected ellipsoid is exactly a disk. For
$r=\sqrt{L P_k L^\top}$ any $|y|\le r$ is attained by
$e=P_k L^\top y/r^2$, and the support inequality excludes
larger values. Thus

$$
\begin{aligned}
 r^2&=P_{11}+2\tau P_{12}+\tau^2(P_{22}+P_{13})\\
    &\quad+\tau^3P_{23}+\tau^4P_{33}/4,\\
 r&\le R_\rho+\tau R_s+\tau^2 R_a/2 .
\end{aligned}
$$

The last line uses the triangle inequality for component
errors. Apply it again to the two integral errors.
$\square$
Constant envelopes contribute $\bar B_E\tau^2/2$ and
$\bar B_C\tau^3/6$. A basic forecast sets
$\hat{\mathcal J}_C=0$ and $\bar B_C=J_m$. The arc
correction in Section 2 requires bounds
recomputed through $\tau$ with no future gyro in frozen axes.

### Bounding the Two Model Errors

For a held command, enclose the bicycle state
$(p_E^{[k]},\psi_E^{[k]},v,r)$ from initial pose $(0,0)$,
the velocity disk and the gyro interval. Carry tire stiffness,
friction and actuator uncertainty through the same dynamics.
From a set $Y$ and over a substep of length $l$, seek a
box $D$ satisfying $Y+[0,l]f_E(D,u)\subset\operatorname{int}D$.
First exit proves slab coverage. The endpoint lies in
$Y+l f_E(D,u)$. Enclose the coupled tire forces across
saturation, including all branches met by $D$. Rotate
the resulting body acceleration enclosure through the
slab yaw interval. The largest distance from the nominal
acceleration bounds $B_E$ there. Alternatively, the image
of $p_E^{[k]}(\tau)-\tau v_k$ directly encloses
$\mathcal A_E$. Its distance from the numerical nominal
integral includes integration error. A failed enclosure
cannot certify a candidate.

A second target bound avoids growth from a uniform jerk
estimate. Evaluate $S=V\tau+A\tau^2/2$ at the lower
and upper parameter endpoints. Monotonicity gives
$S\in[S_-,S_+]$. Write
$D=\int_0^S e^{\mathrm i(\gamma+\kappa l)}dl$, with initial
course $\gamma$ in frozen axes. For nominal arc length
$\hat S\ge0$, set $s_m=\min(S_+,\hat S)$ and
$\Delta_S=\max_\pm|S_\pm-\hat S|$. Comparing common arc
length first, then bounding the unmatched length, gives

$$
 |D-\hat D|\le\Delta_S+\int_0^{s_m}
                 \min(2,\eta_d+l R_\kappa)\,dl .
$$

This requires resolved speed. Propagate body yaw by
adding $\kappa S$ to the initial yaw interval. For unresolved
motion allow the full circle and use the jerk bound.
Since $p=\rho_k+D-\tau v_k-\mathcal A_E$, a second disk
has radius $R_\rho+\tau R_v+R_E$ plus the displacement
bound. Use the smaller valid disk with its own center.
Neither bound requires independence.

### One-sided prediction with future measurements

Apply the forecast disk to one hold. The next command can use new
measurements. Even a perfect future estimate need not
follow today's nominal trajectory. In
$X_i-\bar X_i=(X_i-\hat X_i)+(\hat X_i-\bar X_i)$,
the observer bounds only the first difference.
We instead propagate a lower bound on separation.

Fix a unit inertial normal $n$ throughout one hold and
write $q_n=n^\top(p_C-p_E)$, $v_n=\dot q_n$ and
$a_n=n^\top\ddot p_C$. All projections use this same
physical axis. For a control period $h>0$ choose a lookahead
$\lambda\ge h$ and $0\le\eta<1$. Set

$$
 z_n=q_n+\lambda v_n,\qquad c_h=\lambda h+h^2/2 .
\tag{3a}
$$

Subscripts $i$ and $+$ denote consecutive controller decisions. Project the frozen-frame identity and its first
derivative and add them with weights $1,\lambda$. With
$X_n=(q_n,v_n,a_n)^\top$ this gives

$$
\begin{aligned}
 z_{n,+}-\eta z_{n,i}&=\ell_\eta X_{n,i}-M_E(u)+M_C,\\
 \ell_\eta&=(1-\eta,\lambda(1-\eta)+h,c_h),\\
 M_E(u)&=\int_0^h(\lambda+h-t)n^\top\ddot p_E(t)\,dt,\\
 M_C&=\int_0^h c_{h-t}\dot a_n(t)\,dt .
\end{aligned}
\tag{3b}
$$

For the radar metric use rows $(1,0,0)$, $(1,\lambda,0)$
and $\ell_\eta/(1-\eta)$. For ego translation use
$(1,0)$ and $(1,\lambda)$. Each support is in meters.

In local time, $\dot a_n$ is the projection of the target
jerk onto the fixed axis. Integrating $c_{h-t}\ge0$ gives

$$
 |M_C|\le D_C=J_m(\lambda h^2/2+h^3/6).
\tag{3c}
$$

Represent $n$ in the current body frame by its estimated
unit vector $\hat n_i=R(\hat\psi_{E,i})^\top n$, using
$\hat\psi_{E,i}=\arg\hat q_i$. The true vector differs
by at most $\bar r_{q,i}$. For a real row $l$ define

$$
 b_i(l)=\hat n_i^\top(l\hat X_i)-\bar r_{q,i}|l\hat X_i|
                  -\sqrt{lP_i l^\top}.
\tag{3d}
$$

Here the complex number $l\hat X_i$ denotes a planar
vector. Project the estimation error along the true unit
axis and use the chord bound on the center. This proves
$lX_{n,i}\ge b_i(l)$, with no independence assumption.

For $\bar r_{q,i}\ge1$ the preceding lower bound is negative
for every nonzero row, since the projection of the
center is at most its norm. An alternative is to choose
a unit vector $m_i$ in the current ego frame. For each
compatible realization freeze $n_i=R_E(t_i)m_i$ during
the hold. Then $R_E(t_i)^\top n_i=m_i$ identically, so

$$
 b_i^{\rm body}(l)=m_i^\top(l\hat X_i)-\sqrt{lP_i l^\top}.
$$

This lower bound follows by projecting the same error
ellipsoid. All realizations use the same observable
$m_i$ and command. The physical axis need never be
reconstructed. In the following directional tests one
may use this row with zero initial axis error. Bound
the relative yaw throughout the hold when projecting
accelerations and footprints. Retain the heading
uncertainty in velocity recovery and in any separate
inertial terminal test. In the next bound let $b_i$ denote
the chosen row and $r_{\rm ax}$ its axis error allowance,
equal to $\bar r_{q,i}$ for the inertial axis and zero for the
body projection.

**Lemma (Future guard bounds).** On a reachable family suppose
$P_i\preceq\bar P_i$, $r_{\rm ax}\le r_*$, $|lX_i|\le U_l$ and
$lX_{n,i}\in[L_l,H_l]$. With $\sigma_l=\sqrt{l\bar P_i l^\top}$,
every compatible measurement satisfies

$$
 L_l-2\sigma_l-2r_*(U_l+\sigma_l)\le b_i(l)\le H_l .
\tag{3d.1}
$$

**Proof.** The true projection differs from the projected estimate
by at most $\sigma_l+r_{\rm ax}|l\hat X_i|$. The chosen row subtracts the
actual support and axis allowance once more. Apply the triangle
inequality $|l\hat X_i|\le U_l+\sigma_l$. The upper bound follows
from $b_i(l)\le lX_{n,i}$. $\square$

Apply (3d.1) to the position, safety coordinate and moment rows.
Even with exact heading this sufficient test pays twice the support
radius. Physical boundary membership alone does not guarantee that
a fresh observation passes an entry test.

The implementation keeps the original inertial axis by default.
With `feedback.resetBodyAxis` enabled, the supplied unit direction
is interpreted in the current body frame at each decision. Summary
rows 8 through 10 give that direction and zero initial axis error.
Successor images must be computed in the reset frame and include
the freshly evaluated position, lookahead and moment bounds. The
neutral continuation retains its own certificate.

### A Directional Test on the Innovation Signal

The controller can condition its next action on a scalar
functional of the continuous radar residual. Consider any
window $[s,t]$ ending at a decision. Write $r=t-u$,
$\theta(u,t)=\int_u^t r_m(v)\,dv$ and $T(r)=e^{Nr}$.
Let $X_b(t)$ solve the observer equation from $\hat X(s)$
with the injection term suppressed and all other inputs
held to the same histories. Define

$$
\begin{aligned}
 B_\nu={}&e^{-\alpha(t-s)}\tau(s)
       +\int_s^t e^{-\alpha r}\omega(u)\,du,\\
 F(u)={}&\sqrt{\chi}\,e^{-\alpha r/2-\mathrm i\theta(u,t)}\nu(u),\\
 k_l(u)={}&e^{\alpha r/2}lT(r)K/\sqrt{\chi}.
\end{aligned}
$$

The common rotation commutes with $N$. Variation of
constants and integration of the scale equation give

$$
\begin{aligned}
 l\hat X(t)&=lX_b(t)+\int_s^t k_l(u)F(u)\,du,\\
 \tau(t)&=B_\nu-\|F\|_2^2>0 .
\end{aligned}
\tag{3d.1a}
$$

Here $\|\cdot\|_2$ denotes the time $L^2$ norm. These
identities analyze the continuous trajectory. The
controller reads its output without resetting either state.

Fix one observable unit body direction $m$ and a common
real time function $p$ of unit $L^2$ norm. For each row set

$$
\begin{aligned}
 x&=B_\nu^{-1/2}\int_s^t p(u)m^\top F(u)\,du,\qquad |x|\le1,\\
 c_l&=m^\top(lX_b(t)),\qquad d_l=\int_s^t p(u)k_l(u)\,du,\\
 A_l&=\sqrt{B_\nu}\,d_l,\qquad r_l^2=lP_\infty l^\top,\\
 \sigma_l^2&=B_\nu\big(r_l^2+\|k_l-d_lp\|_2^2\big).
\end{aligned}
$$

All quantities used for dispatch must be computable
from the observed history. A constant $p$ or a normalized
polynomial times an exponential allows the integrals to
be accumulated with finitely many moments.

**Directional innovation envelope.**
Fix $X_b(t)$, $B_\nu$, $p$ and $m$. Over the closed
ball $\|F\|_2^2\le B_\nu$, the minimum of the body
projection bound at given $x$ obtained from the window identity is

$$
 f_l(x)=c_l+A_lx-\sigma_l\sqrt{1-x^2}.
\tag{3d.2}
$$

On the closed ball its minimum over all $x$ is

$$
 c_l-\sqrt{A_l^2+\sigma_l^2}.
\tag{3d.3}
$$

**Proof.**
Write $F=\sqrt{B_\nu}\,xp m+F_\perp$
in the real Hilbert space of planar signals. Then
$F_\perp$ is orthogonal to $pm$. The remaining squared
energy $B_\nu(1-x^2)$ splits between $\|F_\perp\|_2^2$
and the output scale. The projected center contribution
of $F_\perp$ is bounded below by
$-\|k_l-d_lp\|_2\|F_\perp\|_2$. Equality is obtained along
$-(k_l-d_lp)m$ when this function is nonzero.
Cauchy--Schwarz allocates the remaining norm between
this term and the support radius in proportion to
$\|k_l-d_lp\|_2$ and $r_l$, proving (3d.2).
The zero coefficients follow by continuity. Maximizing
$-A_lx+\sigma_l\sqrt{1-x^2}$ gives (3d.3).
$\square$

The ball may contain signals inconsistent with the
dynamics. Its lower bound remains valid on every
compatible subset. In particular, using just one
projection without accounting for the orthogonal
signal energy could overstate clearance.

For each candidate action require $f_l(x)\ge d$ on
every applicable row. With $b=c_l-d$ this is equivalent to

$$
\begin{aligned}
 b+A_l x&\ge0,\\
 (A_l^2+\sigma_l^2)x^2+2A_l b x+b^2-\sigma_l^2&\ge0 .
\end{aligned}
\tag{3d.4}
$$

Intersect these intervals and the certified observation
region for action $j$ to form $\mathcal S_j$. Require

$$
 \bigcup_j\mathcal S_j=[-1,1]
 \iff \forall x\in[-1,1]\ \exists j:\ x\in\mathcal S_j .
\tag{3d.5}
$$

Select an action only after observing the projection.
For a single common row with only the threshold varying,
the smallest threshold already covers the union. A gain
from switching requires competing restrictions.

Use the same observable $p,m$ for all rows. For an
inertial direction with uncertain heading, project along
its estimated body direction and subtract a uniform
bound on the heading penalty from $c_l$. For families
of histories, lower-bound $c_l$, upper-bound $\sigma_l$
and test both endpoint slopes enclosing $A_l$. If only
$B_\nu$ varies, the row is affine in $\sqrt{B_\nu}$ at
fixed $x$, so testing the two endpoint budgets suffices.
Cover all admissible inputs, sensor histories
and unobserved signal components. Different
projections require a joint coverage test.

### Sampled directional feedback

**Directional feedback.**
Suppose $\overline M_E(u)$ bounds the ego moment from
above on the whole compatible hold. For a reference $z_r$
and allowance $d_i\ge0$, require

$$
 \boxed{\overline M_E(u)\le b_i(\ell_\eta)-D_C-(1-\eta)z_r+d_i.}
\tag{3e}
$$

Then every covered successor satisfies
$z_{n,+}\ge\eta z_{n,i}+(1-\eta)z_r-d_i$.
If $\ddot q_n\ge-M$ almost everywhere, $M\ge0$, then
for $0\le t\le h$,

$$
 q_n(t)\ge(1-t/\lambda)q_{n,i}+(t/\lambda)z_{n,i}-Mt^2/2 .
\tag{3f}
$$

**Proof.**
Insert (3c), (3d) and (3e)
into (3b). Integrate the relative acceleration
lower bound twice and substitute $v_n=(z_n-q_n)/\lambda$
at the left endpoint. Both coefficients of the initial
coordinates are nonnegative throughout the hold.
$\square$

For the nonlinear bicycle, enclose the held flow as in
Section 3. Rotate its body acceleration
through every compatible yaw. If $A^+$ bounds this
signed projection from above throughout the hold, use
$\overline M_E=c_h A^+$ and $M\ge\max(0,L_C+A^+)$.
A negative $A^+$ credits motion away from the target.
The same input must satisfy the tire, state and transition
limits throughout. This test requires no inverse tire map.

For a common inertial axis with varying references
and gains, start a scalar reference
at a certified lower bound on $z_{n,0}$ and update it by
$\bar z_{i+1}=\eta_i\bar z_i+(1-\eta_i)z_{r,i}$.
Whenever a causal action enforces (3e)
at every reachable information state, induction gives
$z_{n,i}\ge\bar z_i-R_i$ with $R_0=0$ and

$$
\begin{aligned}
 R_{i+1}&=\eta_i R_i+d_i,\\
 R_i&\le\bar\eta^iR_0+
              (1-\bar\eta^i)\bar d/(1-\bar\eta)
\end{aligned}
\tag{3g}
$$

for $0\le\eta_i\le\bar\eta<1$ and $0\le d_i\le\bar d$.
Iterate (3f) with these lower bounds.
The estimate controls only a one-sided loss. It gives
neither transverse tracking nor clearance for arbitrary
references. A change of axis requires new entry bounds.

Online error bounds also enter robust output-feedback tube MPC
[Köhler, Müller and Allgöwer](https://arxiv.org/abs/2105.03427).
For invariance between control updates see
[Breeden, Garg and Panagou](https://arxiv.org/abs/2103.03677).
Here (3e) uses a single projection of the joint error for a held
nonlinear command. Each new observation can select the next command.

### A Fresh Cover and a Retained Certificate

Let $\Theta_t$ be the complete states compatible with the
prior, applied commands and observations through $t$.
Include persistent parameters and biases, physical motion
constraints and actuator memory. Let $\mathcal O_k$
be an outer cover obtained by imposing both observer bounds
on common physical variables together with the sensor and
model constraints. A new plan must cover all of $\mathcal O_k$.
Denote joint flow by $\Phi_h^u$, the exact forecast by
$\mathcal X_t(h;u)=\Phi_h^u(\Theta_t)$ and the stored
first endpoint cover by $D_1$. Express both covers at the
same physical time and in common coordinates, retaining
the original frame of each certificate.
Carry the radar states $(\hat X,\tau)$, the ego states
$(z_E,U,c_\psi,s_\psi)$, the initialization data and clock
for $R_j^0$, the stored arc $(q_g,\theta_g)$ and any
residual moments used for dispatch.
For every compatible motion impose the joint ego bound
on $Z=(p_E,qv)^\top$ with the same $q$ used for the radar
frame. Enclose tire feedback over all admissible signals
and actuator states, including its inactive case whenever
the test is undecided. At each successor propagate and
intersect the arcs for every compatible history. Enclose
all resulting centers, widths and recentered velocities.
When $S_\psi=0$ only the joint arc becomes unrestricted
by this fact. Retain the other valid arcs and use the
first velocity bound. Preserve the original joint inequality
about $q_c$ and include the arc reset in the policy memory.
Enclose all required observer flows over the full
signal histories. In set images $\Phi_h^u$ takes the union
over compatible future signals and trajectories. In a
pointwise expression it denotes any such realization,
and extrema include all branches. For a causal policy
$\mathsf S_\delta u$ retains its memory and the remaining
hold time, conditioned on the observed prefix.

**Joint coverage.**
Suppose the prior, models, sensor bounds, enclosure
arithmetic and stored prediction cover every compatible
execution. At admission set $F=\mathcal O_0$. After a
certified prefix $\delta$, let $D_1$ denote the predicted
cover assigned to the observed branch. Define

$$
 z_{\rm true}(t+\delta)\in\Theta_{t+\delta}
 \subseteq F^+=D_1\cap\mathcal O_{k+1}\subseteq D_1 .\tag{3h}
$$

For the exact family and the restricted policy,

$$
 \mathcal X_{t+\delta}(h;\mathsf S_\delta u)\subseteq\mathcal X_t(h+\delta;u).\tag{4}
$$

**Proof.**
Continuous radar coverage, (E6) and (H2) apply to each compatible
history. Every such history also followed the executed
input from the old entry set, so its image belongs to
$D_1$. This proves (3h) by induction.
Restricting histories and composing flows gives
(4).
$\square$
The intersection is a proof device. Each plan is checked
on its own complete cover. The fresh ellipsoid need not
lie inside the old prediction. The stored policy keeps its
original bounds even when revalidation on the fresh cover
would fail.

The observer stores no measurement history. The exact family serves
as a mathematical comparison set. Preserve target identity throughout.
The physical forecast must include every member of its entry set.
A change of axes rotates vectors and translates poses consistently.

## 4. Robust clearance and terminal continuation

### Robust rectangle clearance

Let $B_E,B_T$ be the congruent closed body rectangles centered at the
vehicle reference points. Write $\langle n,x\rangle=n^\top x$,
$h_B(n)=\sup_{x\in B}\langle n,x\rangle$ and $R_{ET}=R_E^\top R_T$.
The rectangles meet exactly when $\rho$ belongs to
$Z=B_E\oplus(-R_{ET}B_T)$. The signed clearance is

$$
 g(z)=\max_{|n|=1}
 \{\langle n,\rho\rangle-h_{B_E}(n)-h_{B_T}(-R_{ET}^\top n)\}.
\tag{5}
$$

Indeed, the last two supports sum to $h_Z(n)$. Outside $Z$ the
projection of $\rho$ onto $Z$ supplies a maximizing unit normal.
Inside, the largest disk centered at $\rho$ contained in $Z$ has radius
$\min_{|n|=1}(h_Z(n)-\langle n,\rho\rangle)$. Thus $g$ is positive
outside, zero at contact and negative in overlap.

For a common policy $u$, define the worst compatible clearance

$$
 G_t(h;u)=\inf_{z\in\Theta_t}g(\Phi_h^u(z)).
\tag{6}
$$

### Forecast distance dual

For heading $\psi$ use $h_i(n,\psi)=l_i^B|m_1|+w_i^B|m_2|$
with $m=R(\psi)^\top n$ and the two half-dimensions. Add the
rotated offset projection if the body reference is off center.
Let $\bar h_i(n)$ maximize this support over the full heading
interval in decision axes. Each corner projection is a sinusoid.
Check its two endpoints and any interior maximum. For unit $n$,

$$
 \underline g_k(\tau,u,n)=n^\top\hat p-R_p-\bar h_E(n)-\bar h_T(-n),
 \qquad \max_{|n|=1}\underline g_k(\tau,u,n)\le G_{t_k}(\tau;u).
\tag{6a}
$$

Minimizing the projection over the disk gives $n^\top\hat p-R_p$.
Every actual pair of supports is bounded by their two maxima. Thus
each feasible dual normal supplies a lower bound by (5). The full
circle is available. Separate yaw intervals and the model-error radii
may lose correlations, even when the initial ellipsoid image is exact.

### A terminal policy on information states

Let $\mathcal I$ contain this observer memory,
gyro reading, actuator memory, axis selection rule and all
information needed to specify the compatible joint states,
sensor histories and parameter ranges. Use a common upper
bound $\bar b_n$ on both rectangle supports summed along
$n,-n$ throughout each terminal hold. Set

$$
 D=d_*+\bar b_n,\qquad z_*=D+\lambda hM/2 .
\tag{6b}
$$

Let $\mathcal K_0$ require admissibility and $q_n\ge D$,
$z_n\ge z_*$ for every compatible state. Sufficient
entry tests are $b_i((1,0,0))\ge D$ and
$b_i((1,\lambda,0))\ge z_*$. Let $\mathcal U_g(\mathcal I)$
contain the admissible holds satisfying (3e)
with $z_r=z_*$ and $d_i=0$, including the acceleration and
support bounds. Denote by $\mathcal R(\mathcal I,u)$ all
successor information states under compatible physical
motions, sensor signals, observer flows and controller arc updates. Define

$$
 \operatorname{Pre}(K)=
 \{\mathcal I:\exists u\in\mathcal U_g(\mathcal I),\
             \mathcal R(\mathcal I,u)\subseteq K\}.
\tag{6c}
$$

One command must serve all states indistinguishable at
the decision. Future commands may depend on later readings.

**Feedback continuation.**
Suppose a nonempty $\mathcal K_{\rm FB}\subseteq\mathcal K_0$
admits an executable selector $\mu_f$ witnessing
$\mathcal K_{\rm FB}\subseteq\operatorname{Pre}(\mathcal K_{\rm FB})$.
Then applying $\mu_f(\mathcal I_i)$ each sample maintains
$g\ge d_*$ continuously from every member.

**Proof.**
The directional feedback proposition gives $z_{n,+}\ge z_*$
and $q_n(t)\ge D+Mt(h-t)/2\ge D$ on the hold.
Subtract the support bound in (5).
Successor inclusion permits the same argument from the
next observation, proving the claim by induction.
$\square$

### Finite Feedback Before Neutral Continuation

Let $\mathcal B_0$ contain information states with a
retained certificate for admissible neutral control
forever, including the transition to zero and continuous
design clearance. Section 6 gives a
sufficient test. Membership may be certified from a
predicted physical image before any further measurement.
Define

$$
 \boxed{\mathcal B_{j+1}=\mathcal B_j\cup
   [\mathcal K_0\cap\operatorname{Pre}(\mathcal B_j)].}
\tag{6d}
$$

In this construction $\mathcal R$ includes the successor
certificate and mode. At a neutral transition it includes
all possible physical successors without requiring a new
radar fix. Neutral states need not pass the directional
guard used to reach them.

**Finite feedback handoff.**
Suppose $\mathcal B_0$ is nonempty and retain an
executable predecessor action for each admitted state.
Every finite $\mathcal B_j$ is a safe handoff domain.
With $r(\mathcal I)=\min\{j:\mathcal I\in\mathcal B_j\}$,
a policy choosing a witness at the least rank ensures

$$
 r(\mathcal I^+)\le r(\mathcal I)-1\qquad(r(\mathcal I)>0).
\tag{6e}
$$

It maintains $g\ge d_*$ and enters neutral mode in at
most $j$ holds from $\mathcal B_j$.

**Proof.**
At rank zero execute the saved neutral law.
At rank $r>0$, first membership in (6d)
requires both $\mathcal K_0$ and a common admissible
action into $\mathcal B_{r-1}$. Equation (3f)
gives $q_n(t)\ge D+Mt(h-t)/2$ throughout that action.
Every successor has smaller rank by the universal
quantifier in (6c). Induction proves the claim.
$\square$

A finite construction assigns one held action to each
information cell. First admit cells with a certified
neutral successor. On each subsequent pass admit a cell
only if all successor observations are covered by cells
from earlier passes. Apply (3d.4) and (3d.5) to
check coverage on each prior family. Check physical limits,
(3e) and subsequent membership over the
entire assigned region. In overlaps select the lowest
certified rank using the measured summary and $x$.
This avoids branching on an unobservable prior label.
For a fixed table of $J$ cells, each productive pass
adds at least one cell. Thus at most $J$ productive
passes suffice per threshold. One may reuse a cell
across histories only if its action and successor image
cover their union, including residual moments, scales and actuator
memory. This avoids enumerating paths once such a table
is available. Constructing the images may still be costly.

### Feedback From the First Prediction Step

The current command is common to all hidden states.
At the next sample a new measurement can select a
different command. Fix the axis selection rule, $\lambda$
and $\eta$. Use support and acceleration bounds valid
for the selected axis throughout each hold.
For $\Delta\ge0$ in meters let $\mathcal K_\Delta$ require
admissibility and, for every compatible state,

$$
 q_n\ge D-\Delta,\qquad z_n\ge z_*-\Delta .
\tag{6f}
$$

Let $\mathcal U_\Delta(\mathcal I)$ contain admissible
holds satisfying the acceleration and support bounds
and the shifted guard

$$
 \overline M_E(u)\le b_i(\ell_\eta)-D_C
                  -(1-\eta)(z_*-\Delta).
\tag{6g}
$$

Solving these three scalar tests for the least nonnegative
loss at a given action gives

$$
\begin{aligned}
 \delta_u=\max\bigg\{&0,\ D-b_i((1,0,0)),\\
 &z_*-b_i((1,\lambda,0)),\\
 &\frac{\overline M_E(u)+D_C-b_i(\ell_\eta)}{1-\eta}+z_*\bigg\}.
\end{aligned}
\tag{6h}
$$

Only the three directional tests admit this relaxation.
Tire, transition, flow and sensing requirements still apply.

**One loss bound per hold.**
From $\mathcal K_\Delta$, a hold in $\mathcal U_\Delta$
satisfies

$$
\begin{aligned}
 z_{n,+}&\ge\eta z_{n,i}+(1-\eta)(z_*-\Delta),\\
 q_n(t)&\ge D-\Delta+Mt(h-t)/2,\quad 0\le t\le h .
\end{aligned}
\tag{6i}
$$

Thus $g(t)\ge d_*-\Delta$ and the endpoint obeys the
same physical bounds (6f).

**Proof.**
Use (3e) with $z_r=z_*-\Delta$ and
$d_i=0$. In (3f) the weights on $q_n,z_n$
are nonnegative and sum to one. Substitute
(6f) and $z_*=D+\lambda hM/2$.
Subtract the two footprint supports.
$\square$

The physical endpoint alone does not certify membership
of the next information state. Its observer cover may
include extra states. With a body axis chosen anew, the
endpoint inequalities apply only along the preceding
physical direction. Recompute the entry and moment rows
along the next axis for each successor outside the terminal
seed. Inside the seed use its own certified selector.
Accordingly let $\operatorname{Pre}_\Delta$ use
$\mathcal U_\Delta$ in (6c) and retain the
universal successor test. Fix a certified terminal
layer $\mathcal B_m$ independently of $\Delta$ and $N$.
Define

$$
\boxed{\begin{aligned}
 \mathcal C_0(\Delta)&=\mathcal B_m,\\
 \mathcal C_{j+1}(\Delta)&=\mathcal C_j(\Delta)\cup
 \big[\mathcal K_\Delta\cap
 \operatorname{Pre}_\Delta(\mathcal C_j(\Delta))\big].
\end{aligned}}
\tag{6j}
$$

The initial action must work before the next measurement.
Thereafter, for each compatible observation there must be
one executable action for the entire indistinguishable
family. Store these selectors. For a common projection use
(3d.4)--(3d.5) at
each node with the thresholds in (6f)
and (6g). Check the remaining restrictions
and successor membership on every assigned region.

For a fixed table, take uniform bounds in (6h) over each cell.
Freeze the zero-loss seed and the successor images. Only the resulting
local loss values can change cell eligibility. At each threshold retain
a shortest certified transfer. Upper-bound its density at each depth
by the largest loss among the remaining ranks. This can include
unreachable cells. The smallest peak in this finite search is an
upper bound on (6k) for the corresponding budget of holds.

### Horizon Monotonicity

Count at most $N$ holds before transfer to $\mathcal B_m$.
For a fixed information state define

$$
 \Delta_N^\star(\mathcal I)=
 \inf\{\Delta\ge0:\mathcal I\in\mathcal C_N(\Delta)\},
 \qquad \inf\varnothing=+\infty .
\tag{6k}
$$

**Horizon monotonicity.**
Under valid joint coverage and executable witnesses,
membership in $\mathcal C_N(\Delta)$ guarantees a causal
policy with $g(t)\ge d_*-\Delta$ continuously and design
clearance from handoff onward. Furthermore,

$$
 \boxed{\Delta_{N+1}^\star(\mathcal I)\le
        \Delta_N^\star(\mathcal I).}
\tag{6l}
$$

If finite at any depth, these values converge to a
finite nonnegative limit.

**Proof.**
At depth zero use the finite feedback handoff theorem. At first
membership of positive depth $j$, the stored action gives
(6i) and sends every successor to
$\mathcal C_{j-1}(\Delta)$. Induct on $j$. Earlier
handoff remains available in (6j), so
the feasible loss sets in (6k) are nested
as $N$ increases. Take infima and use monotone convergence.
$\square$

Increasing $\Delta$ also preserves membership by induction
if the same witnesses and covers are retained. Retaining all shorter certificates suffices for
horizon monotonicity in a finite search. No attainment is assumed, even
at the limit. This metric concerns the prescribed guards.
The peak of a policy selected by area need not decrease.
The limit is the infimum over the union of finite-depth
families. A policy that never reaches the terminal domain
may lie outside this union. Compare arbitrary depths before
fixing the online scoring horizon $T$.

For every control decision take
$\bar P=\max\{1,\tau_0\}P_\infty$ from continuous coverage.
With uniform model error bounds, the one-hold radius satisfies

$$
 R_{p,i}(h)\le\sqrt{L(h)\bar P L(h)^\top}
 +\bar B_E h^2/2+\bar B_C h^3/6.
$$

The right side is independent of depth. Future centers
may still spread. The successor tests establish action
availability. Nesting itself also applies to open-loop
families that permit early transfer. Feedback changes which
policies can be certified at a given depth.

### Admissible Maneuvers and Handoff

Write a policy with latest handoff $H\le Nh$ as

$$
\begin{aligned}
 \pi&=(u_0,\mu_1(\mathcal I_1),\ldots,
             \mu_{N-1}(\mathcal I_{N-1}),\pi_f),\\
 \mathfrak I(H;\pi)&\subseteq\mathcal B_m,\qquad Nh\le T .
\end{aligned}
\tag{7}
$$

Use $\pi_f$ from the first certified transfer on each
branch, including immediate transfer. Require membership
for all histories, retaining actuator memory and the
terminal mode. The independently invariant law in
the feedback continuation theorem can also serve as a fixed
seed under persistent sensing. For the neutral seed take
$m=0$. Let $K_f$ be the joint states covered by
the chosen terminal law with its witness.

Related constructions include the causal output policies of
[Ben-Tal, Boyd and Nemirovski](https://www.web.stanford.edu/~boyd/papers/pur_out_control.html)
and the backward reachable sets of
[Liu and Ozay](https://arxiv.org/abs/2207.04726).
Here (6d) uses the observation, actuator memory and a stored certificate.
The finite-rank proof requires no assumption of convergence to the
maximal invariant set. Section 6 gives an analytic case of strict enlargement.

For a neutral policy use the domain of admissible states with
$g(\Phi_s^0(z))\ge d_*$ for all $s\ge0$. Flow composition gives
invariance of this domain. Its validity is independent of (3e).
A simpler terminal model must cover every true continuation and
preserve the handoff relation, including actuator memory and
positive target speed.

## 5. A barrier for the stored maneuver

Fix a common handoff bound $T>0$ and design clearance $d_*>0$ for the entire encounter. Write $\mathcal U_t(T)$ for the causal admissible policies followed
by their causal terminal laws. Require $\mathcal X_t(H;u)\subseteq K_f$
for some $H\in[0,T]$, with (7) in feedback mode. Check the initial
transition and every possible handoff transition. Invariance allows
execution beyond $H$ without extending the charged part of the policy.
Following the predictive control barrier function (PCBF) construction of
[Huang et al.](https://arxiv.org/abs/2502.08400), define the
accumulated shortfall and its optimal value,

$$
\begin{aligned}
 c_t(h;u)&=[d_*-G_t(h;u)]_+,\qquad D_t(u)=\int_0^\infty c_t(h;u)\,dh,\\
 \mathcal V(\Theta_t,T)&=\inf_{u\in\mathcal U_t(T)}D_t(u).
\end{aligned}
\tag{8}
$$

Here $c_t$ is the least nonnegative slack satisfying $G_t+c_t\ge d_*$.
It vanishes from handoff onward. The empty infimum is $+\infty$.
For the nominal control Lyapunov function (CLF) command $\bar u_t$
tracking the prescribed path and fixed cruise speed, the ideal area benchmark is

$$
 \underset{u\in\mathcal U_t(T)}{\operatorname{lex\,min}}
   \ \big(D_t(u),J_{\rm nom}(u)\big),\qquad
 J_{\rm nom}(u)=\int_0^T\|u_{\rm sc}(h)-\bar u_t(h)\|_{W_u}^2\,dh,\quad W_u\succ0 .
\tag{8a}
$$

For scoring only, $u_{\rm sc}$ is the common prefix padded with
zero commands to $T$. For a branching policy use the current hold and zero padding. This fixes the comparison before the future
measurements are known. Execute the certified policy at handoff.
The nominal cost breaks ties among area minimizers in this benchmark.
The controller ranks the finite set of eligible certificates by (10e)
below. Its guarantee starts from a single feasible plan.

**Theorem (Recursive feasibility).** Under (4), admissibility under
restriction and realizable invariant continuation (7), any feasible
plan admits a feasible suffix for every compatible update after a
prefix. This statement requires no minimizer. For the computed
cover the corresponding shift uses (3h) at certified boundaries,
as proved in (10d) below.

**Proof.** Execute a prefix of duration $\delta$ of any feasible $u$.
The shift $\mathsf S_\delta u$ retains the terminal policy from $[H-\delta]_+$ onward.
By (4) and terminal invariance it is feasible
for any new horizon $T'\ge[H-\delta]_+$.
Taking the infimum over the smaller forecast in (4) gives

$$
 G_{t+\delta}(h;\mathsf S_\delta u)\ge G_t(h+\delta;u).
$$

Thus $c_{t+\delta}(h;\mathsf S_\delta u)\le c_t(h+\delta;u)$ even
for nonconvex information sets. Integration yields

$$
 D_{t+\delta}(\mathsf S_\delta u)+\int_0^\delta c_t(h;u)\,dh\le D_t(u).
\tag{9}
$$

This proves the exact shift. $\square$

**Trajectory-wise output-feedback barrier.** Fix the horizon and assume
continuous footprint motion. On a feasible domain of information states
$I$, require a nonnegative $W$ whose zero level guarantees $g\ge d_*$
for every represented physical state. At each $I$ there must be a
common feasible input such that for every compatible trajectory and
every allowed update,

$$
 W(I^+)+\int_0^\delta [d_*-g(z(t+h))]_+\,dh\le W(I).
\tag{9a}
$$

### A scalar score for separation and area

Attach to a feasible plan an integrable density $\xi_t\ge c_t$ with
zero tail from handoff onward. Its budget is

$$
 B(\pi)=\int_0^\infty\xi_t(h)\,dh\ge D_t(u)\ge\mathcal V(\Theta_t,T).
$$

Store the commands, entry sets, densities and terminal continuation in
$\pi$. Write $Q$ for the supremum of $\xi_t$ over the driving segments,
including both bounds at a shared endpoint. Set $Q=B=0$ for $H=0$.
The score on the information state $(F,\pi)$ is

$$
 \boxed{\Lambda=Td_*,\qquad s(\pi)=\mathbf 1_{\{Q(\pi)\ge d_*\}},
 \qquad V_s(F,\pi)=B(\pi)+\Lambda s(\pi).}
$$

The cover $F$ determines feasibility. The offset has units of
meter-seconds. Keep it fixed even when the preview changes.

**Proposition (Exact ordering and sharp offset).** $V_s<\Lambda$
if and only if $Q<d_*$. On any common set, lexicographic comparison
of $(V_s,J_{\rm nom})$ equals comparison of $(s,B,J_{\rm nom})$.
No smaller universal constant offset follows from $H\le T$ and
nonnegativity alone.

**Proof.** For a separating certificate $B\le HQ\le TQ<Td_*$.
Otherwise $V_s\ge\Lambda$. Within a class the offset is constant.
For $0<\varepsilon<1/2$ a triangle of height $d_*$ and base
$2\varepsilon T$, zero elsewhere, has indicator one and area
$\varepsilon\Lambda$. A trapezoid on $[0,T]$ of height
$(1-\varepsilon)d_*$ with two ramps of duration $\varepsilon T$
has indicator zero and area $(1-\varepsilon)^2\Lambda$. For any
$c<\Lambda$ and small enough $\varepsilon$,
$c+\varepsilon\Lambda<(1-\varepsilon)^2\Lambda$, reversing the
order. The example uses continuous densities without additional
dynamical restrictions. $\square$

After a prefix, retain the original suffix $\pi^-$ independently of
any new search. Accept a feasible replacement $\pi^+$ only if

$$
 V_s(F^+,\pi^+)\le V_s(F^+,\pi^-).
\tag{10}
$$

The suffix itself gives equality. For the exact family, (9) and the
preceding pointwise comparison justify its density. For a finite
cover, retain the full domain on which each arrow was verified.

### Independent certificates on a common physical state

A finite controller can enforce the budget without constructing the intersection
in (3h). Write one certified interval as

$$
 D_i \xrightarrow[\delta_i]{u_i,\,\xi_i} D_{i+1}.
\tag{10a}
$$

For **every** state in $D_i$ the common input segment is admissible,
including its transition, and

$$
 \Phi_{\delta_i}^{u_i}(D_i)\subseteq D_{i+1},\qquad
 g(\Phi_h^{u_i}(z))+\xi_i(h)\ge d_*
 \quad(z\in D_i,\ 0\le h\le\delta_i).
\tag{10b}
$$

Carry the previous input or actuator memory in the state. Endpoints
refer to the same absolute times and persistent labels. The sets
may be exact reachable images of a certified root. In particular, the next interval must
be verified from **all** of its entry cover, including any excess
introduced by enclosing the preceding flow. This condition makes
the interval certificates compose.

**Two endpoint values per segment.** Choose a common unit normal
$n_i$ on segment $i$ and evaluate (6a) on the same certified forecast
at both absolute offsets to get $g_{i,0}(n_i),g_{i,1}(n_i)$.
Enlarged intermediate sets require their own enclosing calculation
for all subsequent state, clearance and terminal checks.

Require absolutely continuous velocities of the target minus ego
corner differences and a uniform bound $A_i$ on their acceleration
norms almost everywhere. Use (14)–(15) below. With
$\varepsilon_i=A_i\delta_i^2/8$ set

$$
\begin{aligned}
 \xi_{im}&=[d_*-g_{i,m}(n_i)+\varepsilon_i]_+,\\
 \xi_i(s\delta_i)&=(1-s)\xi_{i0}+s\xi_{i1},\qquad 0\le s\le1,\\
 B_i&=\delta_i(\xi_{i0}+\xi_{i1})/2,\qquad Q_i^{\rm seg}=\max(\xi_{i0},\xi_{i1}).
\end{aligned}
\tag{10c}
$$

The chord argument in Section 6 proves (10b) for clearance.
The endpoint bounds cover switches of the worst compatible motion and can overestimate shortfall.
Only the two scalars are needed to reconstruct the density.
Keep the controls, segment times, entry sets and terminal witness.

**Branch certificates.** At each depth $i$ use (10a) at every
reachable information node $a\in\mathcal N_i$. The root covers $F$.
For every compatible measurement the endpoint in (10b) must be in
the assigned child cover. The child action is common to all hidden
states sharing the observation. Store the domains, selectors, entry
sets, timing and witnesses. A single chain is a special case.
Set $H\le Nh\le T$ to the latest handoff and pad branches reaching
the terminal policy early with zero shortfall. With nonnegative node
bounds and positive hold times use

$$
 \xi_i(t)=\sup_{a\in\mathcal N_i}\xi_{i,a}(t),\qquad
 B=\sum_i\int_0^h\xi_i(t)\,dt,\qquad Q=\max_i\sup_{0\le t\le h}\xi_i(t).
 \tag{10c.1}
$$

The maximizing branch can change within the hold. Use integrable envelopes. A larger certified
envelope also works. For (6j) use the constant bound $\Delta$ or a
smaller verified loss from (6h) or (10c). This gives $Q\le\Delta$,
$B\le Nh\Delta\le T\Delta$. A table may use the largest local loss
among all cells whose ranks remain possible at that depth.
At immediate handoff $B=Q=0$. Append the zero-density terminal law
and retain its witness. Denote the infimum of $B$ over these policies
by $\mathcal V_{\rm cert}(F,T)$. Then (10b) implies
$\mathcal V(\Theta_t,T)\le\mathcal V_{\rm cert}(F,T)$.

### The stored-plan barrier and the optimal values

**Theorem (Stored maneuver).** Under (3h), admissibility under
restriction, continuous footprint motion and a realizable invariant
handoff under (7) or an independently closed selector, take one certified policy at admission. Retain its
executable suffix, including the original entry sets and witnesses.
At locally finite certified boundaries the augmented state
$I=(F,\pi)$ has the trajectory-wise barrier $V_s$ of (10).
Every feasible replacement satisfying (10) preserves recursive
feasibility. For every compatible execution,

$$
 \boxed{V_s(F^+,\pi^+)+
 \int_0^\delta[d_*-g(z(t+h))]_+\,dh\le V_s(F,\pi).}
\tag{10d}
$$

**Proof.** Apply the first segment, $\delta=\delta_0$. The fresh cover and the original entry set both contain every
compatible history. Equation (3h) gives
$\Theta_{t+\delta}\subseteq F^+\subseteq D_1$. Retain the subtree selected by the observation. Every remaining arrow retains its full entry set, so (10b)
and the terminal check still hold. The suffix fits any horizon
$T'\ge[H-\delta]_+$. At or after handoff use the invariant
self-transition. In the finite construction retain the current rank,
the remaining selectors and the neutral witness. In neutral mode the physical image alone propagates coverage. The observed prefix
only removes possible branches. By (6e) the remaining rank decreases
at each feedback hold after transfer until neutral mode, with zero shortfall in both
stages. Thus search can fail without invalidating the plan.
Deleting a prefix removes area $I_\delta=\int_0^\delta\xi_t(h)\,dh$
and cannot raise the peak. Conditioning can reduce the remaining
suprema in (10c.1) further. Hence $B^-\le B-I_\delta$, $Q^-\le Q$ and

$$
 V_s(F^+,\pi^-)+I_\delta
 \le V_s(F,\pi)-\Lambda(s(\pi)-s^-)\le V_s(F,\pi).
$$

Combining the suffix inequality with (10)
for one segment gives $V_s(F^+,\pi^+)+B_0\le V_s(F,\pi)$.
The removed density dominates the realized shortfall by (10b).
Combine with (10) to obtain (10d). Zero score implies zero area.
By continuity, any strict violation for a represented state would
cost positive area on an interval. At immediate handoff use (7)
directly. This proves (9a) without attainment or differentiability.
The score may jump at $Q=d_*$. The same argument uses (4) after
any prefix for the exact family. $\square$

A cut inside a segment requires a certificate from the entire new
entry set. Changed commands, a new target or an unrelated reset
invalidate automatic transfer. Recomputing or extending the plan
produces an additional candidate.

**Corollary (Optimal values).** For either family, suppose its area
infimum is attained at each decision and apply a corresponding
minimizer. Then its value alone satisfies (9a) at the allowed
updates. Attainment for one family does not imply it for the other.

**Proof.** For a minimum-area policy, suffix feasibility gives
$\mathcal V_{\rm cert}(F^+,T)\le B^-\le\mathcal V_{\rm cert}(F,T)-I_\delta$.
This uses the area of the original suffix regardless of the online
replacement policy. For an exact minimizer
$u^\star$ take $\xi_t=c_t$ in (9), obtaining

$$
 \mathcal V(\Theta_{t+\delta},T')+\int_0^\delta c_t(h;u^\star)\,dh
 \le\mathcal V(\Theta_t,T).
$$

Both integrands dominate the physical shortfall and both zero levels
inherit the stored-plan guarantee. For the exact family with $T'=T$,
$c_t$ is a supremum of continuous individual shortfalls and is lower
semicontinuous. Divide by $\delta$ and take the upper limit as
$\delta\downarrow0$ to get $D^+\mathcal V\le-c_t(0;u^\star)$ at
the decision time. Equivalently $b=-\mathcal V$ has safe set
$\{b\ge0\}$ and $D_+ b\ge c_t(0;u^\star)$. The comparison restarts
at each optimum and allows zero instantaneous decrease at positive
value. The finite-cover result only compares certified boundaries.
$\square$

### Four-step predictive safety filter

1. **Observe.** Run (CT1) and (CT7) with the parallel filters (E1)
   and joint observer (E4). At each decision update the retained arc by
   (H1), recompute the velocity pair by (H3) and read any required
   innovation projection.
2. **Predict.** Propose a current held command from one planner guide
   at admission or the stored branch at later decisions. At each node
   enclose one hold, the next observation and its arc update when required.
3. **Certify.** Work backwards from the terminal policy. Check (6g),
   full physical admissibility and observation coverage at every node.
   Compute (10c.1) over the branches. Retain shorter witnesses.
4. **Select and shift.** Include the stored subtree and use (10e).
   Execute one command and condition on the new observation. Keep
   the original witnesses independently of any fresh proposal. A
   failed search leaves the certified branch executable. At handoff
   execute the terminal selector. Admission requires a first certificate.

### Preserving positive separation across updates

At admission take a nonempty finite set of evaluated certificates
$\mathcal E_{\rm new}$ satisfying (10b), physical constraints, the
handoff and all information restrictions. At updates add the original
suffix. Include its original entry sets and terminal witness even
when a new control basis cannot represent it. Select

$$
 \underset{\pi\in\mathcal E}{\operatorname{lex\,min}}
 \left(V_s(F,\pi),J_{\rm nom}(\pi)\right),\qquad
 \mathcal E=\begin{cases}
 \mathcal E_{\rm new}&\text{at admission},\\
 \mathcal E_{\rm new}\cup\{\pi^-\}&\text{at updates}.
 \end{cases}
 \tag{10e}
$$

Suffix inclusion enforces (10). Check new plans on the full fresh
cover and keep the original certificate for the suffix independently.
Never require the suffix to cover a larger fresh ellipsoid.
There is no hard area cap across a transition into separation.

Compare $J_{\rm nom}$ on the full common interval in (8a). For a
constant command $U_i$ on a hold $I_i$ of length $\Delta_i$, put
$\bar U_i=\Delta_i^{-1}\int_{I_i}\bar u_t(h)\,dh$. Expand the square
using the scoring convention in (8a) to get

$$
 J_{\rm nom}=\int_0^T\|\bar u_t\|_{W_u}^2\,dh+
 \sum_i\Delta_i\left(\|U_i-\bar U_i\|_{W_u}^2-\|\bar U_i\|_{W_u}^2\right).
$$

Only the first integral is common across arbitrary handoffs and grids.
For a shared grid and duration the final reference sum is also common.

**Proposition (Two invariant levels).** The sets
$\mathcal S_d=\{V_s=0\}\subseteq\mathcal S_+=\{V_s<\Lambda\}$
are positively invariant at certified decisions. They guarantee
$g\ge d_*$ and $g>0$, respectively, throughout execution.

**Proof.** Nonnegativity and (10d) preserve both levels. The zero
level was proved above. In $\mathcal S_+$, (10b) gives
$g\ge d_*-Q>0$. If any evaluated feasible plan separates, every
winner of (10e) does. Induction and the invariant continuation give
strict separation from that decision. The bound need not stay
uniformly positive. $Q\ge d_*$ leaves contact undecided. $\square$

### From the score to physical separation

Write $s^\pm=s(\pi^\pm)$ and $B^\pm=B(\pi^\pm)$. A suffix below
$\Lambda$ can only be replaced by another plan below it. Deleting
the executed prefix cannot raise the peak. Expanding (10) gives

$$
 s^+\le s^-\le s(\pi),\qquad
 \mathcal V(\Theta_{t+\delta},T)\le\mathcal V_{\rm cert}(F^+,T)
 \le B^+\le B^-+\Lambda(s^--s^+).
 \tag{10f}
$$

The binary indicator can drop only once. A positive area jump requires
$s^-=1$ and $s^+=0$. For $T=2$ s and $d_*=1$ m, a triangular suffix
of height $1.10$ m over one second costs $2.55$ m·s in score. A
triangle of height $0.80$ m over two seconds costs $0.80$ m·s.
Replacing the former increases area by $0.25$ m·s and certifies
a gap of $0.20$ m. The minimum-area benchmark need not decrease.

**Corollary (Cumulative shortfall).** Assume the stored maneuver
theorem with locally finite updates $t_j$ after admission $a$.
Let $B_{\rm rem}(t)$ be the remaining active area, $B_a=B_{\rm rem}(a)$,
$E(t)=\sum_{a<t_j\le t}[B_j^+-B_j^-]_+$ and
$C(t)=\int_a^t[d_*-g(z(\tau))]_+\,d\tau$. Then

$$
 C(t)+\mathcal V(\Theta_t,T)\le C(t)+B_{\rm rem}(t)
 \le B_a+E(t)\le B_a+\Lambda s(\pi_a).
 \tag{11}
$$

**Proof.** Flow composition and coverage give a feasible exact suffix
at any time. Between changes $\dot C\le\xi$ and
$\dot B_{\rm rem}=-\xi$ almost everywhere. At updates $C$ is continuous. Conditioning can only reduce the remaining area.
Sum the integrated inequalities and positive jumps. By (10f) the sum
has at most one nonzero term and vanishes for a separating admission.
$E$ is only an analysis quantity. $\square$

**Corollary (Peak shortfall).** Under the cumulative shortfall hypotheses, take $\mathcal A_t=\{z(t)\}$
for the realized motion or $\mathcal A_t=\Theta_t$ for the worst
compatible motion. For the active suffix $u_t$, define

$$
 f_t(h)=\sup_{z\in\mathcal A_t}[d_*-g(\Phi_h^{u_t}(z))]_+,\qquad q(t)=f_t(0).
$$

Assume a common Lipschitz bound $L_g>0$ for $f_t$ on each executed
prefix and up to its first zero on each recovery suffix. Then

$$
\begin{aligned}
 q(t)^2&\le\mathcal W(t)=L_g B_{\rm rem}(t)+q(t)^2/2
                \le\mathcal W(a)+L_gE(t),\\
 \inf_{z\in\mathcal A_t}g(z)&\ge d_*-\sqrt{\mathcal W(a)+L_g E(t)}.
\end{aligned}
\tag{12}
$$

Thus $\mathcal W(a)<d_*^2$ precludes contact even when the initial
gap is below the design clearance.

**Proof.** For any nonnegative $L_g$-Lipschitz function $f$ on $[r,s]$,
integration of $|(f^2)'|\le2L_g f$ gives

$$
 |f(s)^2-f(r)^2|\le2L_g\int_r^s f(h)\,dh .
\tag{12a}
$$

On an executed prefix $f_t\le\xi_t$ and $q(t+\delta)\le f_t(\delta)$
by (4). Equation (12a) bounds the increase in $q^2$ by
$2L_gI_\delta$ while the area decreases by $I_\delta$.
At an update the exact family can only contract relative to its
prediction, and the physical pose stays continuous. Thus $\mathcal W$
increases by at most $L_g[B^+-B^-]_+$. Sum these bounds. Terminal
continuation ensures a first zero on the remaining suffix. Applying
(12a) to that zero yields $q(t)^2\le2L_gB_{\rm rem}(t)$, proving (12).
Before any positive jump $E=0$, so $\mathcal W(a)<d_*^2$ guarantees
$q<d_*$. A jump enters $\mathcal S_+$, which preserves separation
thereafter. The original numerical floor need not persist. $\square$

For exact area minimizers with $E=0$, (9) gives the same result with $\mathcal V$
in place of $B_{\rm rem}$ at decision times. The peak bound is sharp
given only the rate, budget and initial shortfall. A rise from $q(a)$
to $Q\ge q(a)$ at rate $L_g$ followed by a return to zero at rate
$-L_g$ costs exactly $(Q^2-q(a)^2/2)/L_g$.

## 6. Supporting bounds

These calculations give sufficient bounds for (6), (7) and (12).
The shift argument uses the joint forecast and terminal invariance
directly.

### Exact evaluation at one pose

**Lemma (Two segments for congruent rectangles).** Reduce the relative heading modulo $\pi$ to
$\delta\in[-\pi/2,\pi/2]$. In the axes of the heading bisector put
$x=(|w_1|,|w_2|)$, $w=R(-\delta/2)\rho$,
$c=\cos(\delta/2)$ and $s=|\sin(\delta/2)|$. For half-length $l$ and
half-width $b_w$ define

$$
\begin{aligned}
 P&=(2(lc+b_ws),0),\quad Q=(2lc,2b_wc),\\
 R&=(0,2(b_wc+ls)),\\
 \eta&=\max\{(c,s)\cdot(x-Q),(s,c)\cdot(x-Q)\}.
\end{aligned}
$$

Then $g(z)=\operatorname{sgn}(\eta)\operatorname{dist}(x,[P,Q]\cup[Q,R])$.

**Proof.** The two orientations are opposite about the bisector. Applying
$|a+b|+|a-b|=2\max(|a|,|b|)$ to each pair of support terms gives

$$
 h_Z(n)=2l\max(c|n_1|,s|n_2|)
       +2b_w\max(s|n_1|,c|n_2|).
$$

Reflection in either axis preserves $Z$ and cannot increase the
distance to a point in the same quadrant. For $n_1,n_2\ge0$, the
support above equals $\max\{n\cdot P,n\cdot Q,n\cdot R\}$ since
$c\ge s$. The boundary in that quadrant consists of the two stated
segments with outward normals $(c,s)$ and $(s,c)$. Their half-planes
determine the sign, including the collinear case $c=s$. $\square$

This evaluates the full unit-circle support expression (5). Keeping only the face projections
can underestimate exterior distance near a corner.

### Clearance over an interval

In decision axes write
$D_{k\ell}=p(\tau)+R(\psi_T^{[k]})c_\ell-R(\psi_E^{[k]})e_k$ for the difference of a
target and an ego corner. Equation (5) gives
$g=\max_{|n|=1}\min_{k,\ell} n^\top D_{k\ell}$.
For each body corner $c$ with angular rate $\Omega$, differentiating
$p+R c$ twice bounds its acceleration by
$|\ddot p|+|c|(|\dot\Omega|+\Omega^2)$. Thus a sufficient $A_i$ is

$$
 \sup\left(|\nabla_r v|+a_E(|\dot r|+r^2)
 +\sqrt{A^2+(\kappa V^2)^2}
 +a_T(|\kappa A|+(\kappa V)^2)\right),
\tag{14}
$$

where $a_E,a_T$ in this section denote corner
radii. Take the supremum over the full entry set and interval.

For any pair set $f(s)=n_i^\top D_{k\ell}(t_i+s\delta_i)$.
Then $f(s)+A_i\delta_i^2 s(1-s)/2$ is concave since its second
derivative is nonpositive almost everywhere and its derivative
is absolutely continuous. It lies above its endpoint chord. Thus

$$
 f(s)\ge(1-s)g_{i,0}(n_i)+s g_{i,1}(n_i)
       -A_i\delta_i^2/8 .
\tag{15}
$$

The same lower bound holds for the minimum over pairs and therefore
for the signed clearance. Convexity of the positive part bounds
shortfall by the chord of the inflated endpoint shortfalls for the
entire entry set, which proves (10c). Independently
maximizing the two endpoints over directions would break this proof.
No polynomial intersection is required.

### Clearance rate in relative coordinates

Each unit projection is $1$-Lipschitz in the largest vertex
displacement. Extrema preserve this bound and a common rotation
preserves $g$. Thus

$$
 |g(D')-g(D)|\le\min_{\alpha\in\mathbb R}\max_{j,\ell}|D'_{j\ell}-R(\alpha)D_{j\ell}|.
$$

Set $D'=D(t+h)$, $D=D(t)$ and $\alpha=\omega h$. Divide by
$|h|$ and pass to the limit for each real $\omega$. Along absolutely
continuous vertex paths this gives, almost everywhere,
$$
\begin{aligned}
 |\dot g|&\le\inf_{\omega\in\mathbb R}\max_{j,\ell}
      |\dot D_{j\ell}-\omega JD_{j\ell}|\\
 &\le |\dot p_T-\dot p_E|+a_E|r|+a_T|\Omega|.
\end{aligned}
$$
The second bound uses $\omega=0$, with $a_E,a_T$ the
maximum corner radii.
Any trial rotation gives an upper bound. A common rigid rotation
contributes zero at its own angular rate.

Taking the positive part preserves a Lipschitz bound, as does a
supremum over a family with the same bound. On intervals of certified
zero shortfall use rate zero. Bound all
other intervals uniformly, including replacement plans through recovery for (12).

### An invariant neutral continuation

A sufficient projection certificate can be supplied by a verified
handoff domain. For every ego in that domain and every admissible tire
parameter, require an admissible neutral continuation and a bound $U$
on every future footprint projection along a unit normal $n$ relative
to the handoff ego center. The terminal tube must lie in this domain.
For a lower handoff target corner projection $L_0$, require
$L_0-U\ge d_*+D$ where $D$ bounds subsequent projection loss.
For an outgoing straight course that loss is zero.
More generally, allow an ego envelope $U+\sigma t$ with
$\sigma>0$. For a straight target with nonnegative tangential
acceleration, lower speed $V_->0$ and worst course angle
$\theta<\pi/2$ to $n$, require $V_-\cos\theta\ge\sigma$.
Every target corner then advances at least as fast as the
envelope, so $L_0-U\ge d_*$ suffices. The following displacement
bounds use $\sigma=0$. For $|\kappa|\ge k_0>0$
the diameter $2/k_0$ bounds center displacement. Add at most twice the
corner radius for body rotation. A domain and $U$ supplied as assumptions make this a
conditional handoff. They require independent justification for the
physical system.

The following sufficient certificate for (7) uses one normal along
the entire neutral continuation of a state. Each finite segment may use its own normal.

#### A weighted rolling cone

Under neutral input let $x=(v_y,r)^\top$, $D=\operatorname{diag}(m,I_z)$,
$b_f=(1,l_f)^\top$, $b_r=(1,-l_r)^\top$ and $w_i=b_i^\top x$.
Choose a length $d_c>0$ and a slope $k>0$. Write

$$
 P_c=\operatorname{diag}(1,d_c),\quad y=\|P_c x\|,\quad
 0<v_x\le V_+,\quad y\le k v_x .
$$

The length $d_c$ sets the weight on yaw rate. On this cone $s_i=|w_i|/v_x\le\bar s_i=k\sqrt{1+(l_i/d_c)^2}$. At zero
drive let $D_i=\mu_i F_{z,i}$ and

$$
 f_i(s)=D_i\left[1-\left(1-\min\{C_i s/(3D_i),1\}\right)^3\right].
$$

Concavity and $f_i(0)=0$ give $F_{y,i}=-a_i w_i/v_x$ with
$a_i=f_i(s_i)/s_i\in[f_i(\bar s_i)/\bar s_i,C_i]$, extended by
$C_i$ at zero. Thus with $e_1,e_2$ the coordinate vectors,

$$
 v_x\dot x=-A_0 x,\qquad
 A_0=D^{-1}\sum_i a_i b_i b_i^\top+v_x^2 e_1e_2^\top .
$$

Let $\operatorname{sym}(M)=(M+M^\top)/2$. Require, uniformly over
the admitted vehicle parameters,

$$
 \operatorname{sym}(P_c A_0 P_c^{-1})\succeq\lambda_f V_+ I,
 \qquad \lambda_f>0 .
$$

For each vehicle the matrix is affine in $(a_f,a_r,v_x^2)$, so the
eight vertices of the two slope intervals and $[0,V_+^2]$ suffice.
At $v_x^2=0$ only the matrix is evaluated. Since
$v_x\,d(y^2)/dt\le-2\lambda_f V_+ y^2$, we have $\dot y\le-\lambda_f y$ for $y>0$, and $x=0$ is invariant.

Let $0\le F_d(v)/m\le\ell v$ on $[0,V_+]$. Choose the cone and
decay rate to satisfy the following inequality and define $S$ by

$$
 \ell+\frac{k^2V_+}{2d_c}\le\lambda_f,\qquad
 S=v_x+\frac{y^2}{4d_c\lambda_f}.
$$

Since $\dot v_x=-F_d(v_x)/m+v_y r$ and $|v_y r|\le y^2/(2d_c)$,
we have $\dot S\le0$ and $\dot v_x\ge-\lambda_f v_x$. Thus
$y/v_x$ cannot increase. The field points inward or is tangent at
both upper boundaries $S=V_+$ and $y=k v_x$, and
$v_x(h)\ge v_x(0)e^{-\lambda_f h}$ excludes finite-time loss of
rolling. Local uniqueness and these bounds give forward invariance
of $v_x>0$, $S\le V_+$, $y\le k v_x$ and continuation on every
finite interval. This argument also holds for a convex blend with
$\dot x=-x/\tau$ if $1/\tau\ge\lambda_f$ and the longitudinal
equation is unchanged. The remaining state and actuator limits must
admit the neutral law.

#### Separation along a fixed normal

Use a continuous lift of $\psi_E$. Since $|r|\le y/d_c$, the left
endpoint of $I(z)$ below is nondecreasing and the right endpoint is
nonincreasing along the neutral flow,

$$
 I(z)=[\psi_E-\Gamma,\psi_E+\Gamma],\qquad
 \Gamma=y/(d_c\lambda_f).
$$

Fix a unit inertial normal $n$ and let $a_E=\max_{e\in B_E}|e|$.
Define

$$
\begin{aligned}
 \sigma_n(z)&=S(z)\left[\max_{\phi\in I(z)}
                  \langle n,e(\phi)\rangle\right]_+,\\
 K&=\sqrt{1+a_E^2/d_c^2},\qquad R_f(z)=Ky/\lambda_f .
\end{aligned}
$$

Both factors of $\sigma_n$ are nonnegative and nonincreasing.
For each ego point $p_e=p_E+R_E e$, the projection of
$s_E v_x$ is at most $\sigma_n$. The remaining speed is bounded by
$|v_y|+a_E|r|\le Ky$. Hence

$$
 \langle n,\dot p_e\rangle\le\sigma_n+Ky,\qquad \dot R_f\le-Ky .
\tag{16}
$$

Write $U_E(z,n)$ for the maximum current ego projection and
$\mathcal B_T(s)$ for the target rectangle at elapsed time $s$.
Its least projection in a frame moving at speed $\sigma$ along $n$ is

$$
 L_T^\sigma(z,n)=\inf_{s\ge0}
 \min_{p\in\mathcal B_T(s)}\{\langle n,p\rangle-\sigma s\}.
$$

The separation surplus is

$$
 F(z,n)=L_T^{\sigma_n(z)}(z,n)-U_E(z,n)-R_f(z)-d_* .
\tag{17}
$$

**Lemma (Fixed normal).** On the invariant rolling domain with admissible neutral continuation,
$F(z,n)\ge0$ for some unit $n$ defines a positively invariant
subset of $K_f$.

**Proof.** Put $z_h=\Phi_h^0(z)$, $\sigma=\sigma_n(z)$ and
$\sigma'=\sigma_n(z_h)\le\sigma$. Integrating the pointwise
bound and restricting the target infimum to times after $h$ give

$$
\begin{aligned}
 U_E(z_h,n)&\le U_E(z,n)+\sigma h+R_f(z)-R_f(z_h),\\
 L_T^{\sigma'}(z_h,n)&\ge L_T^\sigma(z_h,n)
                    \ge L_T^\sigma(z,n)+\sigma h .
\end{aligned}
$$

Subtracting gives $F(z_h,n)\ge F(z,n)$ with the same $n$.
Taking future time zero in the infimum shows that this projection
separates the current rectangles by at least $d_*$. $\square$

Each compatible state may use its own witness under the common
command $u_f=0$. A normal with no positive heading projection gives
$\sigma_n=0$. For a collinear lead traveling at constant speed
$V\ge v_x$ and $y=0$, the forward normal reduces the condition to a
current longitudinal gap of at least $d_*$. These are sufficient
conditions for terminal membership. They impose no restriction on
the target at admission.

#### Evaluating the future target projection

Let $\mu=\langle n,e(\gamma)\rangle$
and $l_0=\min_{x\in\mathcal B_T(0)}\langle n,x\rangle$.
For straight motion with $V>0$ and $A\ge0$, put $q=\mu V-\sigma$, $k=\mu A$. Minimizing
$l_0+qs+ks^2/2$ over $s\ge0$ gives

$$
 L_T^\sigma=l_0+
 \begin{cases}
 -[-q]_+^2/(2k),&k>0,\\
 0,&k=0,\ q\ge0,\\
 -\infty,&\text{otherwise}.
 \end{cases}
$$

For any bounded target orbit, $\sigma>0$ gives $L_T^\sigma=-\infty$.
For $\sigma=0$ and $\kappa\ne0$, put $O=p_T+Je(\gamma)/\kappa$.
Each target corner follows $O+R(\kappa s(h))(x(0)-O)$.
Its projection is bounded below by $\langle n,O\rangle-|x(0)-O|$,
with equality when the radius points along $-n$. Under (1) with
$A\ge0$ the travel is unbounded, so every corner attains this
minimum within one revolution. Minimize over all corners.
For a terminal family, verify the projection and admissibility
conditions for every member, including lateral and yaw uncertainty.

### A Strict Feedback Advantage in Straight Following

#### A Common Command and Two Feedback Actions

Consider straight longitudinal motion with common known
heading, exact IMU, zero steering, no lateral motion or
road load and shared constant friction $\mu\in[0.75,0.90]$.
The static loads sum to $mg_0$, so $\dot V_E=\mu g_0\beta_r$
with $g_0=9.81$ in SI units. Require $V_E>0$ and allow
the input transitions below. Take constant $V_C\in[1.4,1.5]$,
$V_E(0)\in[0.7,2.2]$ and $q_n(0)\ge D+12$ on the forward
axis with exact longitudinal supports. Use controller
hold $h=\lambda=1/4$ and $\eta=1/2$.

At the same friction and $V_C=1.4$, the two extreme
ego speeds remain $1.5$ apart under any common command
history. Keeping the slower one positive forces the
faster one to close at more than $0.1$ indefinitely.
No common longitudinal command history maintains
clearance forever on this family.

Coast for one hold. At its end let $y$ estimate $v_n$
with error at most $w$. Set $2c=1.4-0.45(0.90)g_0h$.
The two sufficient tests are

$$
 \begin{array}{ll}
 y-w\ge0 &\text{coast},\\
 y+w<2c &\text{brake at }\beta_r=-0.45,
 \end{array}
$$

The first test certifies nonclosing motion. The second
gives $V_E>1.4-2c$ before braking, strictly above the
maximum speed loss. The final speed is at most
$2.2-0.45(0.75)g_0h<1.4$. Thus either certified action
allows permanent neutral control after the second hold.

#### A Continuous Observer Certificate

Use the relative chain with no process error and a
valid radar bound at admission and throughout the hold. For radar
bound $\epsilon$ and decay rate $\alpha=24$ in inverse
seconds take $\gamma=\alpha$. Direct substitution gives
equality in the continuous LMI with

$$
 P_\infty=\epsilon^2
 \begin{bmatrix}
 3&3\alpha&\alpha^2\\
 3\alpha&5\alpha^2&2\alpha^3\\
 \alpha^2&2\alpha^3&\alpha^4
 \end{bmatrix},\qquad
 K=\begin{bmatrix}3\alpha\\3\alpha^2\\\alpha^3\end{bmatrix}.
$$

Initialize $\hat X(0)=(\rho_m(0),0,0)^\top$, $\tau_0=1024$.
On $[0,h]$, $\alpha h=6$ and
$B_\nu=1+1023e^{-6}$. For $l=(0,1,0)$ take
$p=k_l/\|k_l\|_2$. Define $\kappa_b=\|k_l\|_2/r_l$. Then

$$
 \kappa_b^2=\tfrac15\int_0^6 e^u(3+u)^2du=13e^6-1 .
$$

Choose the positive radar bound

$$
 \epsilon=\frac{c\sqrt{1+1/(2\kappa_b^2)}}
                  {\alpha\sqrt{5B_\nu}} .
$$

This is an analytic choice for the example. Since
$W_{11}=1/\epsilon^2$ and $W_{22}=2/(\alpha\epsilon)^2$,
the initial error norm is at most
$1+0.8\sqrt2/(\alpha\epsilon)<25<\sqrt{\tau_0}$.

The velocity row has $c_l=0$ and no orthogonal kernel
component. Hence $y=A_lx$ with $A_l=\kappa_b\sigma_l$
and $w(x)=\sigma_l\sqrt{1-x^2}$, where
$\sigma_l=c\sqrt{1+1/(2\kappa_b^2)}>c$.
Choose coast for $y\ge c$ and brake otherwise.
The better test margin is $c+|A_lx-c|-w(x)$.
At $x_*=c/A_l$,

$$
 w(x_*)^2=c^2(1-1/(2\kappa_b^2))<c^2 .
$$

On $[0,x_*]$ the margin decreases since
$\sigma_l x_*/\sqrt{1-x_*^2}<A_l$. It increases to
the right, and for $x<0$ it exceeds $2c-\sigma_l$.
Thus both actions together cover every projection.

Replacing $w(x)$ by its uniform envelope $\sigma_l$
leaves both tests inconclusive at $y=c$. This value is
reachable. Under exact readings the initial error is
$(0,v_n,0)^\top$. With $F=N-KH_o$, $(F+\alpha I)^3=0$,
so $(e^{Fh})_{22}=e^{-6}(1+6-36)$. Taking
$v_n=c/(1+29e^{-6})$ gives $y=c$ within the physical
prior. This comparison uses the same continuous gain
and the same two tests. It does not exclude tighter
uniform bounds obtained with other information.
The margin $c-w(x_*)$ is only about $9.7\times10^{-6}$
meters per second. Keeping $\epsilon$ fixed and reducing
$\tau_0$ to $1023$ still covers the prior and multiplies
$\sigma_l$ by $\sqrt{(1+1022e^{-6})/(1+1023e^{-6})}$,
putting it below $c$. The example establishes existence
of a gap for the stated certificate.

#### Directional Guards and Handoff Depth

Both holds have $v_n\ge-0.8$, $M_E\le0$, $D_C=0$ and
$\ddot q_n\ge0$. Thus $M=0$, $z_*=D$ and throughout
both holds $q_n\ge D+11.6$, $z_n\ge D+11.4$.
For $\ell_\eta=(0.5,0.375,0.09375)$ direct substitution gives

$$
 \sqrt{\tau_0}\,r_{\ell_\eta}<4.72,\qquad
 \sqrt{B_\nu}\,r_{\ell_\eta}<0.278 .
$$

Initially $b_0(\ell_\eta)\ge(D+12-\epsilon)/2-4.72>D/2$.
At the next decision $\ell_\eta X_n\ge D/2+5.6$.
With exact heading the lower row loses at most twice
the support radius, so $b_1(\ell_\eta)>D/2$.
This verifies the zero-loss guard at both decisions.
Use the physical prior for entry and the neutral
certificate with projection slope $1.4$ after either
action. With the neutral seed alone, one hold before
handoff would give a common command followed by zero
forever, which fails for every finite loss. Hence

$$
 \Delta_1^\star(\mathcal I_0)=+\infty,\qquad
 \Delta_N^\star(\mathcal I_0)=0\quad(N\ge2).
$$

This construction relies on the speed-independent
longitudinal force and strict positive-speed constraint.
