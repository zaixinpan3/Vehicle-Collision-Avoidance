# Output-feedback collision avoidance of two rectangles during a positive-speed encounter

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position continuously within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego prediction uses the forward-rolling domain $v_x>0$. The observer bounds target motion and estimates a nominal trajectory on positive-speed arcs.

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
At its absorbing stop the target holds the pose reached at $V=0$. The same motion law defines the observer dynamics and the target flow over the prediction horizon. Terminal membership also assumes this model and its absorbing stop over the entire infinite tail. A physical encounter guarantee lasts while that contract covers the true target, up to confirmed departure. From a moving state let $s(h)=\int_0^h[V+A\tau]_+\,d\tau$. Integrating $dp_T/ds=e(\gamma+\kappa s)$ up to this arc length gives the exact world-frame flow
$$
 p_T(h)=p_T(0)+s(h)\operatorname{sinc}(\kappa s(h)/2)\,e(\gamma+\kappa s(h)/2),\qquad
 \psi_T(h)=\gamma+\kappa s(h)-\beta ,
$$
where $\operatorname{sinc}(x)=\sin(x)/x$ by continuous extension at zero. For an initially absorbed target take $s=0$ and keep its pose. Conditional on the joint state, this flow is independent of the ego input.

**Scope of the manuscript.** The paper specializes (1) to positive
speed from detection through handoff. On a candidate interval of
length $H$, each compatible motion satisfies $\min(V,V+AH)>0$,
so $s(h)=Vh+Ah^2/2$ for $0\le h\le H$. This is a domain assumption
for the paper. The implemented controller retains the full motion
law above. Beyond handoff the paper invokes the terminal coverage
and invariance assumptions of (7). For $\sigma=0$ in the projection
test below, enclosing all forward travel at fixed curvature by a ray
or a full circle suffices independently of the speed profile.

### Relative motion in the measured coordinates

Put $\rho=R_E^\top (p_T-p)$ and $R_{ET}=R_E^\top R_T$. The measured target quantity is $\rho$.

Let $q=R_E^\top \dot p_T$, $s_B=R_E^\top \ddot p_T$, $d_B=q/V$, $\Omega=\kappa V$, and write $\nabla_r z=\dot z+rJz$ for differentiation of a world vector expressed in rotating ego axes. Then $s_B=A d_B+V\Omega Jd_B$ and $\nabla_r d_B=\Omega Jd_B$. Since $\dot\Omega=\kappa A$, differentiation gives the nonlinear relative motion model (NRMM).
$$
 \nabla_r\rho=q-v,\qquad \nabla_r q=s_B,\qquad
 \nabla_r s_B=-\Omega^2q+3A\Omega Jd_B. \tag{2}
$$
Conversely, for $V=\|q\|>0$ recover $A=d_B^\top s_B$, $N=(Jd_B)^\top s_B$, $\Omega=N/V$ and $\kappa=N/V^2$. Along (2), $\dot V=A$, $\dot A=\Omega N-\Omega^2 V=0$ and $\dot N=-A\Omega+3A\Omega=2A\Omega$, hence $\dot\kappa=0$. The physical body yaw is $\psi_T=\psi+\operatorname{atan2}(q_y,q_x)-\arcsin(l_T\kappa)$ modulo $2\pi$. Substitution recovers (1), the same relative-position output and the same four body corners for every admissible ego input. These maps give a bijection of moving trajectories on $|l_T\kappa|<1$. At an absorbing stop the pose is supplied by the forward motion law.

## 2. Coupled ego and target observers

The NRMM in (2) couples the two observers through $q-v$. The ego
observer supplies $\hat v$ from GNSS and inertial measurements.
The target observer uses it to interpret radar motion. Section 3
propagates the error in $\hat v$ into a set of joint vehicle states.
Sections 4 and 5 use that set to bound clearance, preserve a feasible
continuation and prove the output-feedback barrier property.

At the current time $t$ let $z$ contain the ego and target states, persistent parameters, actuator state and any sensor bias $\eta$. The current joint physical domain imposes $V\ge0$, $|l_T\kappa|<1$ and $\beta=\arcsin(l_T\kappa)$. Relative position, ego position, yaw rate and body-frame inertial acceleration obey
$$
 \begin{aligned}
 y_\rho&=R_{E,z}^\top(p_{T,z}-p_z)+\eta_\rho+n_\rho,&
 y_p&=p_z+\eta_p+n_p,\\
 y_r&=r_z+\eta_r+n_r,&
 y_a&=\dot v_z+r_zJv_z+\eta_a+n_a .
 \end{aligned}
$$
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. The continuous observation model assumes relative position is available throughout the in-range encounter. The compensated relative position is $\rho_m=y_\rho-\hat\eta_\rho$. Its residual $e_\rho=\rho_m-\rho=(\eta_\rho-\hat\eta_\rho)+n_\rho$ has bound $\|e_\rho\|\le\epsilon_\rho$, for example the sum of the bias-compensation and noise bounds. The sensor-frame bias persists throughout the encounter. With $w_E=R_Ev$ the inertial ego velocity, define $p_m,a_m,r_m$ by subtracting the corresponding bias estimates from $y_p,y_a,y_r$. Assume $|p_m-p|\le\epsilon_p$, $|a_m-(\dot v+rJv)|\le\epsilon_a$ and $|r_m-r|\le\epsilon_r$.

### Target position at admission

At admission time $a$ write the joint state as $(\chi,x)$, where
$x=p_T(a)$ is the target position in inertial coordinates. The hypothesis
$\chi$ fixes the ego and actuator states, persistent parameters and sensor
biases, and every target variable except $x$. It includes the body
heading, speed, tangential acceleration, sideslip and any stop clock.
Keep every compatible heading at rest. Under the same applied input
history the ego pose is independent of $x$. Let $d_\chi$ denote the
target displacement in (1), with $d_\chi(0)=0$. For $\tau\ge a$,

$$
\begin{aligned}
 p_T(\tau)&=x+d_\chi(\tau-a),\\
 \rho(\tau)&=R_E(\tau)^\top
                \big(x+d_\chi(\tau-a)-p_E(\tau)\big).
\end{aligned}
\tag{2a}
$$

After a braking stop $d_\chi$ stays constant. For a target absorbed at
admission $d_\chi$ vanishes identically. This representation uses the
forward flow even when the current speed is zero.

Let $\mathcal C_{\rm pr}(\chi)$ be the section of the admission prior at
$\chi$. For each observation time $\tau$, let $\mathcal C_\tau(\chi)$
consist of the positions $x$ whose joint sensor residual lies in
$\mathcal N$. Use the input that generated each observation and the same
biases throughout. For example, if $|n_\rho|\le\epsilon$, multiplying
the residual by $R_E$ gives the disk constraint

$$
 \big|x-\big(p_E+R_E(y_\rho-\eta_\rho)-d_\chi(\tau-a)\big)\big|
 \le\epsilon .
$$

All signals are evaluated at $\tau$.
For correlated errors use the section of $\mathcal N$ at the ego
residuals implied by $\chi$. If the prior and noise sections are closed
and convex, so are the position constraints by (2a). For arbitrary
sections and $\delta\ge0$ we have

$$
\begin{aligned}
 \mathcal I_t&=\{\mathrm{pr}\}\cup[a,t],\qquad
 X_t(\chi)=\bigcap_{i\in\mathcal I_t}\mathcal C_i(\chi),\\
 X_{t+\delta}(\chi)&=X_t(\chi)\cap
             \bigcap_{t<\tau\le t+\delta}\mathcal C_\tau(\chi)
             \subseteq X_t(\chi).
\end{aligned}
\tag{2b}
$$

Write $z_t(\chi,x)$ for the joint state reached from $(\chi,x)$ under
the applied input history. The exact information state is

$$
 \Theta_t=\{z_t(\chi,x):x\in X_t(\chi)\}.
$$

The true admission pair satisfies every constraint if the prior,
dynamics and sensor bounds cover the encounter. Its current image
therefore belongs to $\Theta_t$. A hypothesis with $X_t(\chi)=\varnothing$
stays excluded. The nesting in (2b) compares initial positions at the
same admission time, while $\Theta_t$ moves with the vehicles.

### One high-gain law for both vehicles

The ego and target stages share the multistage construction of
[Sharma, Alai and Rajamani](https://doi.org/10.1016/j.trc.2025.105411).
The ego stage uses only GNSS, IMU and ego motion constraints. Its velocity
and yaw rate drive the relative-position stage. Both stages put the
unknown rotation in the input to a linear chain. This gives one set of
filter states for all compatible rotations.

Write $\operatorname{col}$ for vertical stacking. Each chain entry
is a planar vector. A scalar matrix $A$ mixing chain entries acts
as $A\otimes I_2$ on the stack. In particular $e_j y$ places $y$
in block $j$. A planar map such as $J$ or $R_E$ acts on each
block separately. These operations commute.

Let $N_n$ have ones just above the diagonal, $e_j$ be the coordinate columns, $F_n=N_n-L_n e_1^\top$, $L_2=(2,1)^\top$, $L_3=(3,3,1)^\top$. Divide velocity by the observer pole $\lambda>0$ and acceleration by $\lambda^2$ so all rows have units of length. The common high-gain law for a prescribed input $u$ and position measurement $y$ is

$$
 \mathcal D\hat X=N_n\hat X+u+L_n(y-\hat X_1),
 \qquad \mathcal D=\lambda^{-1}\nabla_{r_m}.
$$

Use zero frame rate in inertial axes. In physical units the gain of
row $j$ scales as $\lambda^j$. For $u=u_0+G\theta$ and
$\dot\theta/\lambda=S\theta$, the conditional estimate $B+M\theta$
solves this equation when
$\mathcal D B=F_n B+u_0+L_n y$ and $\mathcal D M=F_n M+G-MS$.
The product rule cancels $MS\theta$. As in
[Zhang's adaptive observer](https://doi.org/10.1109/9.989154),
the measured history is shared. Accuracy at the physical parameter
and identification of that parameter are separate questions.

Both vehicles use the same first-order stage. The input is $y_0$,
and $\gamma$ is the scaled velocity of the coordinate origin.

$$
 \mathcal D y_j=y_{j-1}-y_j-\gamma,\qquad 1\le j\le n_f .
$$

| Signal | $y_0$ | Frame rate | $\gamma$ | $n_f$ |
|---|---|---|---|---|
| GNSS | $p_m$ | $0$ | $0$ | $2$ |
| IMU | $a_m/\lambda_E^2$ | $r_m$ | $0$ | $2$ |
| Radar | $\rho_m$ | $r_m$ | $\hat v/\lambda_T$ | $4$ |

The first two chains use $\lambda_E$. The last uses $\lambda_T$.
Changing the hypothesized heading or target motion changes only
the readout of these eight planar vectors. The ego correction
aligns vectors on the unit circle. For each acceleration angle,
the target readout projects a vector onto a line segment.

### Ego translation and heading

Use the two orthogonal columns of $\mathcal F(v)=[v\;\;Jv]$.
They give $\mathcal F(v)^\top\mathcal F(v)=|v|^2I_2$ and
$R_E v=\mathcal F(v)s_E$. In world axes put
$w=R_Ev$, $a=\nabla_r v$ and $X_E=\operatorname{col}(p,w/\lambda_E)$.
Since $\dot w=R_E a$, the heading rotates the measured acceleration.
Let $\pi_j,\eta_j$ be the GNSS and IMU stages. The readouts are

$$
 b=\operatorname{col}(2\pi_1-\pi_2,\pi_1-\pi_2),\qquad
 m=\operatorname{col}(\eta_2,\eta_1+\eta_2).
$$

Equivalently $\pi_j=b_1-j b_2$, $\eta_1=m_2-m_1$ and $\eta_2=m_1$.
Substitution gives

$$
 \dot b=\lambda_E(F_2 b+L_2p_m),\qquad
 \nabla_{r_m}m=\lambda_E F_2m+e_2a_m/\lambda_E,\qquad
 \hat v=\lambda_E(\hat R_E^\top b_2+m_2).
$$

Here $\hat R_E=R(\hat\psi_E)$ and $\hat s=\hat R_E e_x$.
At zero sensor and filter error, $p_m-b_1=R_E m_1$ and
$b_2=R_E c_v$ with $c_v=v/\lambda_E-m_2$. The first pair uses
measured acceleration. The second can supply information even
in straight cruise. Given a lateral velocity proxy $v_y^p$ on
a resolved forward branch $e_x^\top c_v>0$, put

$$
 y_b=v_y^p/\lambda_E-e_y^\top m_2,\qquad
 b_v=\big(\sqrt{[|b_2|^2-y_b^2]_+},y_b\big)^\top .
$$

The physical prior and dynamics must bound the proxy error. In particular,
a slipping bicycle does not imply $v_y=l_Er$. Omit the second pair from
both sums if the cue or its sign is unresolved. With $\sigma,k_\psi>0$ set

$$
 H=\mathcal F(m_1)^\top(p_m-b_1)+\mathcal F(b_v)^\top b_2,\quad
 I=|m_1|^2+|b_v|^2,\quad
 \dot{\hat\psi}_E=r_m+k_\psi\frac{(J\hat s)^\top H}{\sigma^2+I} .
$$

With the available pairs held fixed, the alignment cost is

$$
 \tfrac12 |p_m-b_1-\mathcal F(m_1)\hat s|^2
 +\tfrac12 |b_2-\mathcal F(b_v)\hat s|^2
 = C-\hat s^\top H ,
$$

where $C$ is independent of heading. Omit the second term when
its cue is unavailable. Since $d\hat s/d\hat\psi_E=J\hat s$,
the correction follows the negative angular gradient of this cost.

Let $\delta=\psi_E-\hat\psi_E$ be wrapped to $[-\pi,\pi]$.
With an exact gyro and $H=Is_E$, it satisfies
$\dot\delta=-k_\psi I\sin\delta/(\sigma^2+I)$. Separating variables gives
convergence from $0<|\delta(0)|<\pi$ precisely when
$\int_0^\infty I/(\sigma^2+I)\,dt=\infty$. In straight cruise with
$a=0$, $m(0)=0$ and no lateral information, $I=0$. The initial heading
ambiguity persists. Retain the gyro prior.

### Target motion in a turning frame

Let $d_I=e(\gamma)$ and $d=d_B=R_E^\top d_I$. Constant curvature
gives $\dot d_I=\kappa J\dot p_T$. Hence $d_I-\kappa Jp_T$ is
constant. For $\kappa\ne0$ it equals $-\kappa J$ times the fixed
turn center $p_T+Jd_I/\kappa$. For straight motion it is simply
the course. Express the same identity relative to the moving ego origin,

$$
 c=d-\kappa J\rho,\qquad \nabla_r c=\kappa Jv .
$$

Indeed $R_E c=d_I-\kappa Jp_T+\kappa Jp_E$. The cancellation
uses no division by speed or curvature. Section 3 uses its integral
between radar observations. Write $\lambda=\lambda_T$, $U=V/\lambda$, $a_*=A/\lambda^2$, $\omega=\kappa U$, $\xi=\kappa a_*$ and $u=v/\lambda$. In this section $u$ denotes scaled body velocity only. The moving state and its equations become

$$
 X=\operatorname{col}(\rho,Uc,a_*c),\qquad
 \frac{\nabla_r X}{\lambda}=N_3 X-e_1u+
 \omega J(e_1\rho+e_2u)+\xi e_3 Ju,\qquad
 \frac{\dot\omega}{\lambda}=\xi,\quad\dot\xi=0 .
$$

### One identity generates the conditional rows

For positive speed put
$(U,a_*)=L(g,\ell)$ with $L>0$, $(g,\ell)=(\cos\phi,\sin\phi)$,
$g>0$, $k=\kappa L$ and $P=Lc$. Thus $(\omega,\xi)=k(g,\ell)$ and
$X=\operatorname{col}(\rho,gP,\ell P)$. Freeze the ego axes and
origin at time $t$. At dimensionless lag $s$ write

$$
 q_t(s)=R_E(t)^\top[p_T^{\rm ext}(t-s/\lambda)-p_E(t)],\qquad q_t(0)=\rho .
$$

Use the signed backward extension of the moving arc here. It only
defines ideal moments. The current forward model still absorbs a
braking target at zero speed. The inertial course minus $\kappa Jp_T$
is constant, so the past course in these axes is $c+\kappa Jq_t(s)$.
Since the scaled past speed is $L(g-\ell s)$,

$$
 -q_t'(s)=(g-\ell s)(P+kJq_t(s)).
$$

For a $C^1$ scalar kernel $f$ write
$\langle f,q_t\rangle=\int_0^\infty f(s)q_t(s)\,ds$. Assume all
integrals converge and $f(s)q_t(s)\to0$. Integration by parts gives

$$
 f(0)\rho+\langle f',q_t\rangle-kJ\langle(g-\ell s)f,q_t\rangle
 =P\int_0^\infty(g-\ell s)f(s)\,ds .
$$

Choose $K_0=0$ and $K_j(s)=s^{j-1}e^{-s}/(j-1)!$ for $j\ge1$.
Each positive-index kernel has mass one, mean $j$ and value
$\mathbf1_{\{j=1\}}$ at zero. Since $K_j'=K_{j-1}-K_j$ and
$sK_j=jK_{j+1}$, the ideal moments $\mathcal Z_j=\langle K_j,q_t\rangle$
satisfy the following identity with $E=0$. For the measured cascade
$\nabla_{r_m}z_j=\lambda(z_{j-1}-z_j)-\hat v$, $z_0=\rho_m$,
$j=1,\ldots,4$, define $h_j=g-j\ell$ and read out

$$
\begin{aligned}
 Y_j(z)&=\mathbf1_{\{j>1\}}z_{j-1}-z_j-kJ(gz_j-j\ell z_{j+1}),\qquad j=1,2,3,\\
 Y(z)&=\begin{bmatrix}-1&h_1\\0&h_2\\0&h_3\end{bmatrix}
 \binom{\rho}{P}+E,\qquad E=Y(z)-Y(\mathcal Z).
\end{aligned}
$$

The four measured stages serve every hypothesis. The transformation

$$
 S_0=\begin{bmatrix}-1&1&-1\\0&1&-2\\0&1&-3\end{bmatrix},\qquad
 S_0^{-1}=\begin{bmatrix}-1&2&-1\\0&3&-2\\0&1&-1\end{bmatrix},
 \qquad Z=S_0^{-1}Y,\quad E=S_0(Z-X)
$$

recovers the original conditional outputs. To verify their dynamics,
use $kh_j=\omega-j\xi$. Applying $\mathcal D+1$ to $Y_j$ with
$(\mathcal D+1)z_j=z_{j-1}-\hat u$, $\hat u=\hat v/\lambda$,
adds $-\xi Jz_j$ from the derivative of $\omega$. The resulting
coefficient $(j-1)\xi$ gives the preceding row. Multiplication by
$S_0^{-1}$ yields

$$
 \mathcal D Z=F_3Z+L_3\rho_m-e_1\hat u+
 \omega J(e_1\rho_m+e_2\hat u)+\xi e_3J\hat u .
$$

Let $\Delta_j=z_j-z_{j+1}$ for $0\le j\le3$.
Write $B=Z(0,0)$. The equivalent companion coordinates are
$B_1=z_1+2\Delta_1-\Delta_2$, $B_2=3\Delta_1-2\Delta_2$,
$B_3=\Delta_1-\Delta_2$ and $Q=\Delta_3$. They form an invertible
change of basis since $\Delta_1=B_2-2B_3$ and $\Delta_2=B_2-3B_3$.

### Minimum number of shared history moments

**Proposition.** For two independent real $C^1$ kernels fixed across
hypotheses, evaluate the two history identities exactly for straight
motion and two nonzero turns with distinct $\ell/g$. Allow arbitrary
smooth perturbations supported compactly inside $(0,\infty)$.
In the class of shared planar integrals with scalar kernels, three
moments are necessary and sufficient if the current fix is available.
Four are necessary and sufficient when both equations use history alone.

**Proof.** Let $V$ span the two kernels. Subtract the known boundary
term from each straight readout to isolate the derivative moments.
Subtracting the straight readout from each turn and inverting the
two independent rows $k(g,-\ell)$ recovers both the $f$ and $sf$
moments. Thus the required kernel space is $\mathcal W=V+V'+sV$.
Independent kernels induce independent functionals since a continuous
kernel integrating to zero against every allowed perturbation vanishes.
For nonzero $f$, the functions $f,sf,s^2f$ are independent since a
polynomial vanishing on an open interval is identically zero. Hence
$sV\subseteq V$ is impossible and $\dim\mathcal W\ge3$.

For history alone every $f\in V$ vanishes at zero. If
$\dim\mathcal W=3$, the two-dimensional spaces $V,sV$ share a
nonzero $sf$ with $f\in V$. Thus $V$ is spanned by $f,sf$ and
$\mathcal W$ by $f,sf,s^2f$. Now $f'=p(s)f$ for a polynomial
of degree at most two. Uniqueness with $f(0)=0$ contradicts
$f\ne0$. The pairs $(K_1,K_2)$ and $(K_2,K_3)$ attain the two
bounds by the kernel recurrences. $\square$

With four ego stages these alternatives use seven or eight planar
stages. The first pair alone does not realize all the outputs below.

### Minimum dimension of the conditional filters

**Proposition (Minimum filter dimension).** Fix positive poles,
initial conditions and the frame rate and origin velocity supplied
to the filters. Allow independent smooth perturbations of the GNSS,
acceleration and radar histories on an open interval before the
readout time, keeping current readings fixed. Suppose the same
filter state must return $b+Rm$ at two distinct heading rotations
$R_a,R_b$ and $Z$ at $(0,0)$ and at a pair $(\omega,\xi)$ with
$\xi\ne0$. Among smooth realizations of these exact conditional
readouts the minimum state dimension is 16.

**Proof.** First recover the stages from the outputs. The two ego
estimates differ by $(R_b-R_a)m$. For headings $\psi_a,\psi_b$,

$$
 \det(R_b-R_a)=4\sin^2((\psi_b-\psi_a)/2)>0 .
$$

Thus the estimates determine $m$ and then $b$. The two changes
of basis from $(\pi_1,\pi_2)$ and $(\eta_1,\eta_2)$ have unit
absolute determinant. The straight radar estimate $B$ likewise
determines $z_1,z_2,z_3$ by a change of basis with unit absolute
determinant. The second row for an accelerating turn gives

$$
 Z_2(\omega,\xi)-B_2=-\omega J(3\Delta_2+z_3)+6\xi J\Delta_3 .
$$

Its coefficient on $z_4$ is $-6\xi J$. Consequently the map from
the eight stages to $\operatorname{col}(b+R_a m,b+R_b m,B,Z_2(\omega,\xi))$
has absolute determinant $[6\xi\det(R_b-R_a)]^2$.

Next show that sensor histories can vary all these coordinates.
Rotate perturbations into inertial axes using the prescribed
frame rate. The common origin forcing cancels in variations.
On either axis the response of stage $j$ to an input perturbation
is integration against the lag kernel

$$
 h_j(\tau)=\lambda e^{-\lambda\tau}
            \frac{(\lambda\tau)^{j-1}}{(j-1)!}.
$$

Within each cascade, the kernels are a common positive factor
times independent monomials. If a linear combination of the stage
variations vanished for all smooth inputs supported inside the
interval, the corresponding kernel would vanish throughout it.
All coefficients would then be zero. Thus one can choose 16 past
input perturbations whose stage variations form a basis, even
when $\lambda_E=\lambda_T$.

The derivative of the selected outputs with respect to the 16
perturbation amplitudes has rank 16. In any smooth realization
it factors through the common state, since the current readings
and query parameters stay fixed. The state therefore needs at
least 16 real coordinates. The eight planar stages attain this
bound and supply the full family of conditional readouts. $\square$

In the cascade, the estimated origin velocity comes from ego
measurements alone. The same rank argument applies if it is
generated internally by a smooth ego stage. Vary the ego inputs
first, then use the independent radar input to vary the four
radar stages while keeping the ego outputs fixed. The derivative
is block triangular with the same full-rank diagonal blocks.

The bound concerns the memory needed to evaluate the same
conditional filters. Heading estimation, intersample prediction
and uncertainty sets require separate accounting. If only a single
motion estimate is required, or the histories are constrained to
an exact noise-free trajectory family, this argument gives no
such lower bound. Recovering the stored vectors from conditional
readouts leaves the physical motion potentially ambiguous.

### Two complementary motion residuals

Eliminate the same planar vector $P$ in adjacent rows. At fixed
$\phi$ both tests are affine in the turn parameter,

$$
\begin{aligned}
 r_{12}&=h_2(Y_1+\rho_m)-h_1Y_2=N_{12}-kJT_{12},\\
 N_{12}&=h_2\Delta_0-h_1\Delta_1,\qquad
 T_{12}=gh_2\Delta_1-2\ell h_1\Delta_2,\\
 r_{23}&=h_3Y_2-h_2Y_3=gZ_3-\ell Z_2=:r_T=N-kJT,\\
 N&=h_3\Delta_1-h_2\Delta_2,\qquad
 T=gh_3\Delta_2-3\ell h_2\Delta_3 .
\end{aligned}
$$

Only the first test uses the current fix directly. Both cancel
translation. The vector $W_L=P+kJ\rho=Ld$ gives $q=\lambda g W_L$
and $s_B=\lambda^2(\ell I_2+kg^2J)W_L$. Use
$\hat P=gZ_2+\ell Z_3$ and $Z_1$ for the nominal estimate.

For fixed $\phi$ with $T\ne0$, resolve $N$ along $T$ and $JT$,

$$
 k_0=\frac{(JT)^\top N}{|T|^2},\qquad S=\frac{T^\top N}{|T|},
 \qquad |r_T|^2=S^2+|T|^2(k-k_0)^2 .
$$

The current motion bounds give a turn interval. If $V\le\bar V$,
$|A|\le\bar A$ and $|\kappa|\le\bar\kappa$, then

$$
 |k|\le\bar\kappa
 \sqrt{(\bar V/\lambda)^2+(\bar A/\lambda^2)^2}.
$$

For the nominal point, project $k_0$ onto this interval intersected
with the design interval. This minimizes the residual at that angle
and leaves one scalar to fit. Start at $\phi=0$ and let primes
denote derivatives with respect to $\phi$. For an interior turn,
Newton's step is $-S/S'$ with $S'=T^\top(N'-k_0JT')/|T|$.
At a fixed endpoint, set $D=N'-kJT'$ and take the least-squares
step $-D^\top r_T/|D|^2$. When $T=0$ all turns give $r_T=N$.
Use zero for the nominal turn there. The constant historical residual
alone admits the full interval or excludes it. The fix can still
constrain the turn. Restrict the angle to
$[-\pi/2,\pi/2]$ and keep the last improving point if a step
is undefined or fails to decrease $|r_T|$.

At ideal straight cruise $\Delta_0=\Delta_1=\Delta_2=B_2\ne0$.
At $(\phi,k)=(0,0)$ both residuals have Jacobian $-[B_2\;\;JB_2]$. Hence $T=B_2$ and $S'(0)=-|B_2|$.
The implicit function theorem gives a unique nearby root under
small perturbations. With an interior turn, Newton's method on
$S$ converges quadratically from a sufficiently close start.
On an interval with $|T|\ge\tau>0$, $|S'|\ge m_0>0$ and
$|k_0'|\le L_0$, suppose $S(\phi_*)=0$. For any pair there with
$|r_T|\le E$, orthogonality and the mean value theorem give

$$
 |\phi-\phi_*|\le E/m_0,\qquad
 |k-k_0(\phi_*)|\le E/\tau+L_0 E/m_0 .
$$

This is a local statement. No point fit selects a physical branch
for the uncertainty calculation.

**A false turn.** Identify $J$ with $i$, fix $\rho=\rho_m=0$,
normalize $V/\lambda=1$ and set current course to one. For constant
speed and $\omega_0=1/\sqrt2$, integration of the backward course
against each $K_j$ gives $z_{j-1}-z_j=(1+i\omega_0)^{-j}$.
Substituting the false pair $\ell/g=1/4$, $kg=\sqrt2$ gives

$$
 \frac{r_{12}}g=\frac12Y_1-\frac34Y_2=0,\qquad
 \frac{r_T}g=\frac14Y_2-\frac12Y_3=\frac{5-i\sqrt2}{54}.
$$

The weighted test below excludes this pair for $R_3<2/\sqrt{783}$.
Thus the fourth moment supplies an additional constraint even with
perfect measurements. Other physical priors may already exclude
the false pair. Neither residual promises global identification.

### Conditional error bound and stopping

At the true parameter, define $e$ as the conditional estimate minus the physical state. Write $e_E$ and $e_T$ for the ego and target errors, respectively. For either chain $\dot e=\lambda F_n e-rJe+d_n$, taking frame rate zero in the ego chain. With $\delta r=r_m-r$, $\delta a=a_m-a$, $\delta u=\hat u-u$, $n_p^c=p_m-p$ and $n_\rho^c=\rho_m-\rho$ (including bias errors), direct subtraction yields

$$
\begin{aligned}
 d_2&=\lambda_E L_2 n_p^c+R_E(e_2\delta a/\lambda_E-\delta r\,Jm),\\
 d_3&=\lambda_T\big[L_3 n_\rho^c+\omega e_1 Jn_\rho^c-e_1\delta u+
           (\omega e_2+\xi e_3)J\delta u\big]-\delta r\,JZ .
\end{aligned}
$$

Let the rows of the invertible matrix $T_n$ be $e_1^\top(F_n+I)^j$ for $0\le j<n$. Then $T_n F_n T_n^{-1}=N_n-I$. The similarity follows from the unit diagonal of $T_n$ and $(F_n+I)^n=0$. Since $J^\top=-J$ and $T_n$ mixes rows, $\langle T_ne,J T_ne\rangle=0$. The largest eigenvalue of the symmetric part of $N_n$ is $\cos(\pi/(n+1))$. Therefore

$$
 D^+\|T_n e\|\le-\lambda(1-\cos(\pi/(n+1)))\|T_n e\|+\|T_n d_n\|.
$$

This gives a continuous input-to-state bound. Initialize from the prior and upper-bound the forcing over the same family. Multiply the resulting scalar radius by $\|T_n^{-1}\|$ for an ordinary ball. In particular, the velocity error for a selected heading includes the term $\lambda_E |b_2|\,|\hat s-s_E|$ in addition to $\lambda_E |e_2^\top e|$. The target bound must include both contributions. Increasing gain also increases noise injection.

For the heading bound let $c_v=v/\lambda_E-m_2$, and write $e_{E,j}$ for the ego error components. The identity

$$
 H-Is_E=\mathcal F(m_1)^\top(n_p^c-e_{E,1})+\mathcal F(b_v)^\top \big(e_{E,2}+R_E(c_v-b_v)\big)
$$

separates sensor and filter errors from the lateral model. For $|H-Is_E|\le D_H$ and $|\delta r|\le\epsilon_r$, the upper angular comparison on $[0,\pi]$ is
$D^+|\delta|\le\epsilon_r+k_\psi(D_H-I\sin|\delta|)/(\sigma^2+I)$.
A physical bound on $c_v-b_v$ must include clipping, model error and any sign ambiguity.

At each hypothesized stop, switch that hypothesis to $X^+=\operatorname{col}(\rho,0,0)$ and zero turn inputs. With $\Pi=\operatorname{diag}(1,0,0)$ the exact error update is $e^+=\Pi e^-+B-\Pi Z^-$. The shared filter stays continuous. Preserve the reached pose and the alternative stop times. The moving point iteration alone cannot resolve an absorbed target.

Let $R_n(t_0)$ bound $\|T_ne(t_0)\|$ on the prior and let
$\bar d_n(t)$ bound $\|T_nd_n(t)\|$ over the entire surviving family.
Writing $\alpha_n=\lambda(1-\cos(\pi/(n+1)))$ gives the explicit bound

$$
 R_n(t)=e^{-\alpha_n(t-t_0)}R_n(t_0)+
 \int_{t_0}^t e^{-\alpha_n(t-\tau)}\bar d_n(\tau)\,d\tau,\qquad
 \|T_n e(t)\|\le R_n(t).
$$

Apply the jump before continuing the comparison on an absorbed branch.
For instance, the triangle inequality gives the new radius
$\|T_3\Pi T_3^{-1}\|R_3(t_{\rm stop}^-)+\|T_3(B-\Pi Z^-)\|$. For the ego, intersect
the angular comparison with the gyro prior and the physical velocity
bounds. The known measured
filter states and the bounded motion domain supply finite uniform
forcing bounds on a finite encounter. Any change of nominal point
requires recentering its error set.

### The first two rows form a closed error system

Multiplication gives $S_0F_3S_0^{-1}=N_3^\top-I_3$ and

$$
 T_3e_T=\begin{bmatrix}-1&2&-1\\2&-1&0\\-1&0&0\end{bmatrix}E .
$$

Thus the homogeneous error in these coordinates is a cascade of
three stable first-order equations. Write $E_{12},Y_{12}$ for the
first two rows, $e_v=\hat v-v$ and $e_\rho=n_\rho^c$. Transforming
$d_3$ gives

$$
 \nabla_r E_{12}=\lambda(N_2^\top-I_2)E_{12}
 +\lambda\binom{-I_2-\omega J}{I_2}e_\rho
 +\binom{I_2+kh_1J}{kh_2J}e_v-\delta r\,JY_{12}.
$$

Put $a_{12}=h_1^2+h_2^2>0$, $m_{12}=1+k^2a_{12}$. By skew
symmetry the two input Gram matrices are $\lambda^2(2+\omega^2)I_2$
and $m_{12}I_2$. The symmetric part of the row dynamics has largest
eigenvalue $-\lambda/2$. The upper norm derivative therefore gives

$$
 \|E_{12}\|\le R_{12},\qquad
 \dot R_{12}=-\tfrac{\lambda}{2}R_{12}+
 \left[\lambda\sqrt{2+\omega^2}\epsilon_\rho+
 \sqrt{m_{12}}E_v+\epsilon_r\|Y_{12}\|\right].
$$

Initialize on the same incoming prior, using a covering radius and
whole-interval upper bounds as for $R_3$. One scalar per moving
cell suffices. The two radii bound different norms. The faster decay
coefficient alone gives no ordering of physical prediction errors.
At absorption stop applying the moving pair test. Keep the original
three-row jump and all stopped alternatives.

## 3. From conditional error to joint prediction

### The fix and the first two rows

For fixed $\rho$ the least-squares minimizer is
$P_*=[h_1(Y_1+\rho)+h_2Y_2]/a_{12}$. The minimum squared error
is $|h_2(Y_1+\rho)-h_1Y_2|^2/a_{12}$. As $\rho$ varies over
the fix disk the numerator vector fills a disk about $r_{12}$
of radius $|h_2|\epsilon_\rho$. Thus the first ball and the radar
disk alone are jointly feasible exactly when

$$
 |r_{12}|\le\sqrt{a_{12}}R_{12}+|h_2|\epsilon_\rho .
$$

There is no singularity at $h_2=0$. This is a quadratic sublevel
in $k$ for fixed angle and common radius. Use the same line
projection as for $r_T$ or a constant test if $T_{12}=0$.

For a fixed physical motion $W_L$, let
$A_j=\mathbf1_{\{j=1\}}I_2+kh_jJ$ and $C_j=Y_j-h_jW_L$.
Then $E_j=A_j\rho+C_j$ and $\sum_{j=1}^2 A_j^\top A_j=m_{12}I_2$.
Completing the square gives

$$
 c_{12}=-\frac{\sum_{j=1}^2 A_j^\top C_j}{m_{12}},\qquad
 m_{12}|\rho-c_{12}|^2\le
 \Delta_{12}=R_{12}^2-\sum_{j=1}^2|A_j c_{12}+C_j|^2 .
$$

A negative budget excludes the motion. Transport the disk to the
same admission position by (2a).

### One factorization of the weighted target error

Fix a moving pair $(\phi,k)$ and let $y=T_3 Z$. Keep $P=Lc$ as
the second coordinate. Scalar entries below multiply planar rows.
The design matrix is independent of $k$,

$$
 T_3X=H_\phi\binom{\rho}{P},\qquad
 H_\phi=\begin{bmatrix}1&0\\-2&g\\1&\ell-g\end{bmatrix},\qquad
 H_\phi^\top H_\phi=\begin{bmatrix}6&\ell-3g\\\ell-3g&a_W\end{bmatrix},
 \qquad a_W=g^2+(g-\ell)^2.
$$

The cross product of the columns is $q=(g-2\ell,g-\ell,g)^\top$.
Thus $q^\top y=r_T$ and
$\nu=|q|^2=6a_W-(3g-\ell)^2>0$. Put
$(\bar\rho,\bar P)^\top=H_\phi^\dagger y$ and
$\alpha=(3g-\ell)/a_W$. The least-squares residual is $qr_T/\nu$,
so $\bar\rho=Z_1-(g-2\ell)r_T/\nu$. By orthogonality, the cost
is the squared residual plus the Gram form in the deviations from
the fit. Completing the square gives

$$
 \boxed{\|T_3e_T\|^2=\frac{|r_T|^2}{\nu}
 +\frac{\nu}{a_W}|\rho-\bar\rho|^2
 +a_W|P-\bar P-\alpha(\rho-\bar\rho)|^2.}
$$

**Turn and position.** Write $\Delta_T=R_3^2-|r_T|^2/\nu$.
A negative budget excludes the pair. Otherwise minimizing over $P$
gives the marginal position disk of squared radius $a_W\Delta_T/\nu$
about $\bar\rho$. Minimizing over the compensated radar disk gives
the necessary and sufficient test for these two constraints alone,

$$
 F_\phi(k)=\min_{\rho,P:\,|\rho-\rho_m|\le\epsilon_\rho}\|T_3e_T\|^2
 =|r_T|^2/\nu+(\nu/a_W)[|\bar\rho-\rho_m|-\epsilon_\rho]_+^2
 \le R_3^2 .
$$

Every feasible physical history passes, even with shared radar and
observer errors. At fixed $\phi$ the readout and hence $r_T,\bar\rho$
and $\bar P$ are affine in $k$. Squared distance to a closed convex
disk is convex. For a common radius the sublevel set on a closed
turn interval is a closed interval or empty. Each tangent inequality
$F_\phi(t)+F_\phi'(t)(k-t)\le R_3^2$ is necessary. A turn-dependent
radius needs a pointwise test or a uniform upper bound. Physical
cuts and unions over angles need not preserve convexity.

Intersect this interval with the first-pair interval and the prior.
The intersection retains the true moving pair whenever both bounds
cover it. As each projection can choose a different $(\rho,P)$,
retain the original two constraints on each common hypothesis.
No independence assumption enters either test.

Without a fix only $|r_T|^2\le\nu R_3^2$ remains. For $T\ne0$ in
the residual decomposition and a common radius, this is equivalent to

$$
 S^2\le\nu R_3^2,\qquad |k-k_0|\le\sqrt{\nu R_3^2-S^2}/|T|.
$$

For $T=0$ the residual is $N$ for all turns. Radar can still
restrict $k$ through $Z_1$. If both slopes vanish the test accepts
the whole interval or excludes it. The local recovery bound can use
any uniform upper bound on $\sqrt{\nu}R_3$ for $E$. No test divides
by $B_2$. Keep every surviving alternative and its position cut.

**Motion and prediction.** Return to $W_L=P+kJ\rho$ only now.
For $\Delta_T\ge0$ put

$$
 r_\rho^2=a_W\Delta_T/\nu,\quad \sigma_P^2=\Delta_T/a_W,\quad
 M=\alpha I_2+kJ,\quad \bar W_L=\bar P+kJ\bar\rho .
$$

The entire error ellipsoid has the representation

$$
 \rho=\bar\rho+r_\rho u,\qquad W_L=\bar W_L+r_\rho M u+\sigma_P v,\qquad
 |u|^2+|v|^2\le1 .
$$

Since $MM^\top=(\alpha^2+k^2)I_2$, the motion image is a disk
about $\bar W_L$ with squared radius
$r_\rho^2\|M\|_2^2+\sigma_P^2=m_\rho\Delta_T/\nu$, $m_\rho=6+k^2a_W$.
For fixed $W_L$, put $w'=W_L-\bar W_L$. Substitution into the
last two squares gives
$(\nu/a_W)|\rho-\bar\rho|^2+a_W|w'-M(\rho-\bar\rho)|^2$.
The position coefficient is $m_\rho I_2$ and its minimizing
center is $c_0(W_L)=\bar\rho+(a_W/m_\rho)M^\top w'$.
The minimum of these two terms is $(\nu/m_\rho)|w'|^2$.
Thus the conditional position radius squared is
$(\Delta_T-(\nu/m_\rho)|w'|^2)/m_\rho$ whenever nonnegative.

For horizon $h$ put

$$
 b_h=\int_0^{\lambda h}[g+\ell\tau]_+\,d\tau,\quad
 D_{b_h}=\int_0^{b_h}R(kx)\,dx=
 b_h\operatorname{sinc}(kb_h/2)R(kb_h/2).
$$

Integration of $R'(kx)k=kR(kx)J$ gives $I_2+kD_{b_h}J=R(kb_h)$,
including at $k=0$. Thus the target center in the current frozen axes is

$$
 \rho+D_{b_h}W_L=R(kb_h)\rho+D_{b_h}P .
$$

The deviation from the image center is
$r_\rho(R(kb_h)+\alpha D_{b_h})u+\sigma_P D_{b_h}v$. Both matrices lie
in the span of $I_2,J$, so the two rows of this map are orthogonal
and equally long. The image of the error ellipsoid alone is exactly
the disk

$$
\begin{aligned}
 m_h&=\bar\rho+D_{b_h}\bar W_L,\\
 R_h^2&=r_\rho^2\|R(kb_h)+\alpha D_{b_h}\|_2^2+\sigma_P^2\|D_{b_h}\|_2^2 .
\end{aligned}
$$

This includes $k=0$, $h=0$ and a zero budget. Additional restrictions
can shrink the image.
With $\operatorname{ang}(v)=\operatorname{atan2}(v_y,v_x)$ for
$v\ne0$, the future body heading on the moving branch is
$\operatorname{ang}(W_L)+kb_h-\arcsin(l_Tk/|W_L|)$.
Both pose components freeze at a predicted stop. Retain all compatible
headings on an initially absorbed branch.

**Same physical forecast.** At $g=1$, $\ell=k=0$ take exact ego
velocity and frame rate, ideal center readings, and a radar error
bound $\epsilon_\rho>0$. In units of $\epsilon_\rho$, the steady
radii are $R=\sqrt{19}/(1-1/\sqrt2)$ and $2\sqrt2$. The position
and motion deviations $x',p'$ obey $|x'|\le1$ and

$$
 \tfrac32|x'|^2+2|p'-\tfrac32x'|^2\le R^2,\qquad
 \tfrac12|x'|^2+2|p'-\tfrac12x'|^2\le8.
$$

At $\lambda h=1$ maximize $|x'+p'|$. Align the residual with $x'$.
For $u=|x'|$ the two support functions are
$5u/2+\sqrt{(R^2-3u^2/2)/2}$ and
$3u/2+\sqrt{(8-u^2/2)/2}$. Both derivatives are positive on
$[0,1]$. The maxima are about $12.988$ and $(3+\sqrt{15})/2
\approx3.436$. The second maximizer satisfies the weighted bound.
Keeping both constraints reduces this analytical radius by $73.54\%$.
This calculation omits the additional joint history shape and
physical priors. An interval cut alone cannot produce the reduction
for an already fixed pair.

### Future position and body heading for a general error shape

For the moving branch let $b=\ell/g=A/(\lambda V)$, $o=kg=\kappa V/\lambda$,
$W=gW_L=Vd/\lambda$, $\sigma_h=b_h/g$ and
$D_h=\int_0^{\sigma_h}R(ox)\,dx$. Substitution into the center and
heading formulas above gives the pose in the frozen current axes,

$$
 p_T^{E_t}(h)=\rho+D_h W,\qquad
 \psi_T^{E_t}(h)=\operatorname{ang}(W)+o\sigma_h-\arcsin(l_T o/|W|).
 \tag{2c}
$$

The new motion coordinate $W$ absorbs $g$. It is the scaled velocity
$\tilde w=w/\lambda$ in the manuscript's numerical forecast. The
manuscript uses $W$ for $W_L$ and $D$ for $D_h$ in (2c).
The conditional state is $X=H\theta$ with
$\theta=\operatorname{col}(\rho,W)$ and

$$
 H=\begin{bmatrix}
 I_2&0\\ -oJ&I_2\\ -boJ&b I_2
 \end{bmatrix}.
$$

The first two block rows give full column rank. For fixed $(b,o)$
write $\hat Z=Z$ and let $P$ be a symmetric positive semidefinite
$6\times6$ shape matrix such that

$$
 \hat Z-H\theta\in P^{1/2}\mathbb B_6 .
 \tag{3}
$$

Here $\mathbb B_j$ is the Euclidean unit ball in $\mathbb R^j$.
For example the transformed bound uses
$P=R_3^2(T_3^{-1}T_3^{-\top})\otimes I_2$.
Assume that $P$ commutes with simultaneous planar rotations, as
this example does. Equivalently, each block is of the form
$A=aI_2+b'J$, as follows by equating the entries in $AJ=JA$.
Such a block satisfies $AA^\top=(a^2+b'^2)I_2$. Sums, products,
transposes and inverses where defined preserve the rotation symmetry.

For $P\succ0$, put $M=H^\top P^{-1}H\succ0$,
$\theta_0=\operatorname{col}(\rho_0,W_0)=M^{-1}H^\top P^{-1}\hat Z$,
$\Delta=1-\|\hat Z-H\theta_0\|_{P^{-1}}^2$ with $\|v\|_A^2=v^\top Av$.
The symmetric diagonal blocks of $M$ and its Schur complement
are scalar multiples of $I_2$. Write
$M_{11}=m I_2$, $\Gamma_P=M_{12}/m$ and
$M_{22}-m\Gamma_P^\top\Gamma_P=\nu_P I_2$, where $m,\nu_P>0$.
Since $H^\top P^{-1}(\hat Z-H\theta_0)=0$, (3) is equivalent to

$$
 m|u_\rho|^2+\nu_P|W-W_0|^2\le\Delta,\qquad
 u_\rho=\rho-\rho_0+\Gamma_P(W-W_0).
$$

For $\Delta<0$ the section is empty. Otherwise the center
$\rho+D_h W$ ranges over the disk

$$
 m_h+R_h\mathbb B_2,\qquad
 m_h=\rho_0+D_hW_0,\qquad
 R_h^2=\Delta\big(1/m+\|D_h-\Gamma_P\|_2^2/\nu_P\big).
\tag{3a}
$$

Indeed, for each unit $n$ the projection of
$u_\rho+(D_h-\Gamma_P)(W-W_0)$ attains its upper bound at a
nonnegative multiple of $\operatorname{col}(n/m,(D_h-\Gamma_P)^\top n/\nu_P)$.
The bound is independent of $n$ by the block identity above.
For a general positive definite shape the same projection has
radius $\sqrt{\Delta\,n^\top L_h M^{-1}L_h^\top n}$ about $m_h$,
where $L_h=[I_2\;\;D_h]$. Its image can be an ellipse.
For the companion shape with $R_3>0$, the change of coordinates gives
$m=m_\rho/R_3^2$, $\nu_P=\nu/(m_\rho g^2 R_3^2)$,
$\Gamma_P=-a_W (\alpha I_2-kJ)/(g m_\rho)$,
$W_0=g\bar W_L$, $\rho_0=\bar\rho$ and
$\Delta=\Delta_T/R_3^2$. Thus (3a) recovers the same disk.
Physical restrictions can shrink either image. For singular $P$
require the residual in (3) to lie in $\operatorname{range}P$
with squared $P^\dagger$-norm at most one. Keep every compatible
branch, including singular sections and stops.

### Both residuals in the joint error shape

For $b=\ell/g$ and $o=kg$, let $c$ be the block row with

$$
 cz=-(1-3b)\Delta_1+(1-2b)\Delta_2+
 oJ\{(1-3b)\Delta_2-3b(1-2b)\Delta_3\}.
$$

Thus $r_T=-g\,cz$. The moving consistency test and the nominal
fit use the same coefficients. For a joint shape $P_z$, a compatible
ideal history must satisfy $c\mathcal Z=0$. Hence $cz$ belongs
to $(cP_zc^\top)^{1/2}\mathbb B_2$ if the shape covers $z-\mathcal Z$.
Equivalently test the range and the pseudoinverse quadratic form.
The condition is exact for this linear section of the error ellipsoid.
Physical constraints can further restrict it. The angular form stays
finite as $g$ approaches zero. On an absorbed branch use the stopped
model and retain the reached pose.

For the first pair, represent $J$ by $i$. Write
$d_\Delta=(\rho_m-z_1,z_1-z_2,z_2-z_3)^\top$ and let $D$ be
its coefficient matrix on $z$. With rows

$$
 n=(1-2b,b-1,0),\qquad t=(0,1-2b,2b(b-1)),\quad u=n-io t,
$$

we have $r_{12}/g=u d_\Delta$. Its ideal value using $\rho$ and
$\mathcal Z$ is zero. The shape and fix give the necessary condition

$$
 |u d_\Delta|\le\sqrt{u D P_z D^* u^*}+|1-2b|\epsilon_\rho .
$$

The triangle inequality permits correlated errors. For a whole cell
hold $n,t$ at its central ratio and bound the support by the larger
value at the endpoints of the incoming $o$ interval, since it is a
norm of an affine map. Add $(|\delta n|+\sup|o|\,|\delta t|)M$
for row variation, with componentwise upper bounds on the absolute
row changes and a column $M\ge |d_\Delta^{\rm ideal}|$. For example
use $M=|d_\Delta|+|D|\sqrt{\operatorname{diag}P_z}+e_1\epsilon_\rho$
with componentwise operations. For instance if $b$ is within $r$ of its midpoint,
use $|\delta n|\le r|n'|+r^2|n''|/2$ and the same formula for $t$,
with derivatives at the midpoint. The allowance follows by writing the central
row on measured data as its action on the error plus the row
difference on the ideal data. This constant allowance yields an
outer quadratic turn test. For an unbounded ratio use $x=1/b$
and the polynomial rows $x^2 n(1/x),x^2 t(1/x)$ throughout, including
their limits at zero. These tests require no inversion of a singular
shape. An unresolved cut leaves the incoming alternatives available.

Define an ideal reference to bound these coordinates without selecting a point estimate.
At a moving state put $d=d_B$ and $w=q=Vd$. In frozen ego axes the signed backward extension has $s=V\tau-A\tau^2/2$,
$$
 d_-=R(-\kappa s)d,\qquad
 h_-=\rho-\int_0^s R(-\kappa x)d\,dx.
$$
The integral uses a virtual extension determined by the current
state. Its signed speed may be negative before admission. To describe
the same coordinates through braking to rest, augment the target with
a signed speed clock. Use $(p_T,d_I,\nu,A,\kappa)$ in inertial axes, with $|d_I|=1$,
$\nu=V>0$ at a moving state, and
$$
 \dot p_T=[\nu]_+d_I,\quad \dot d_I=\kappa[\nu]_+Jd_I,\quad
 \dot\nu=A,\quad \dot A=\dot\kappa=0 .
$$
After braking to rest ($A<0$, $\nu\le0$), $d_I$ keeps the incoming course
and $d_s=\nu/A$ is the elapsed time since stopping. In the current
frozen axes put $d=R_E^\top d_I$. The backward position $h_-$ above uses
$s_-(\tau)=-A[\tau-d_s]_+^2/2$. This follows by integrating
$[\nu-Au]_+$ from $0$ to $\tau$. The extension is constant up to $d_s$
and joins the braking arc at the stop. A target at rest throughout has $h_-=\rho$ for all
$\tau$, and retains every compatible body heading. The augmented flow has the semigroup property. Integrating the clock, speed and course over successive intervals
gives the same extended state as integrating over their union.

For $j=1,\ldots,4$, let $\lambda>0$ and put $k_j(\tau)=\lambda^j\tau^{j-1}e^{-\lambda\tau}/(j-1)!$ and $\mathcal Z_j=\int_0^\infty k_jh_-d\tau$, $\mathcal Z_0=\rho$. The polynomial travel bound ensures convergence.
If $p_T^{\rm ext}$ denotes the target trajectory extended as above, then
$h_-(t,\tau)=R_E(t)^\top(p_T^{\rm ext}(t-\tau)-p_E(t))$.
Along this extension $(\partial_t+rJ)h_-=-\partial_\tau h_--v$.
Each kernel has unit mass and $k_j h_-$ vanishes at infinity.
Integration by parts gives a boundary contribution $k_j(0)\rho$,
which is $\lambda\rho$ for $j=1$ and zero otherwise. Using
$k_1'=-\lambda k_1$ and $k_j'=\lambda(k_{j-1}-k_j)$ for $j>1$
yields the moment dynamics and their measured realization. The same
identity holds across the braking stop by continuity of the joined
position histories.
$$
 \nabla_r \mathcal Z_j=\lambda(\mathcal Z_{j-1}-\mathcal Z_j)-v,\qquad
 \nabla_{r_m}z_j=\lambda(z_{j-1}-z_j)-\hat v,\quad z_0=\rho_m .
$$
Only the fixed-dimensional states are propagated. The integral defines the ideal coordinates against which the observer error is measured.

On a moving arc the change of variable $s=\lambda\tau$ recovers
the generating identity of Section 2. At an absorbing stop the
history remains continuous. Switch the conditional state by the
jump rule and retain the pose instead of imposing a moving residual.

**The metric under a change of coordinates.** Identify planar vectors
with complex numbers and let $A$ be the conditional linear readout of
the four moments at a fixed moving pair. Since $A\mathcal Z=X$, a
Hermitian joint error shape $P_z$ gives

$$
 z-\mathcal Z\in P_z^{1/2}\mathbb B_{\mathbb C^4}
 \quad\Longrightarrow\quad
 T_3 e_T\in T_3 A P_z^{1/2}\mathbb B_{\mathbb C^4}.
$$

The shape in (3) can therefore be the real representation of
$A P_z A^*$. The least scalar radius containing the entire transformed
image is $\|T_3 A P_z^{1/2}\|_2$. A uniform upper bound on this norm
suffices in the weighted turn test. The corresponding first-pair
radius is $\|(S_0 A)_{1:2}P_z^{1/2}\|_2$. Direct row projection
can retain anisotropy and the fourth moment restriction. When
the shape supplies the cuts, no separate comparison radius needs
to be carried for the pair.

For any outer ellipsoid of $(\rho,W)$ in the scaled coordinates of
(2c), write $m=(m_1,m_2)$ for its center and $S$ for its Hermitian
shape. The position image must meet the fix disk, requiring
$|m_1-\rho_m|\le\sqrt{S_{11}}+\epsilon_\rho$. Enlarge this allowance
by any separate position remainder. For $S_{11}>0$, define
$G=S_{21}/S_{11}$ and $\sigma^2=S_{22}-|S_{21}|^2/S_{11}$.
The row $[-G,1]$ has squared support $\sigma^2$, including for
rank-deficient shapes. Substitution into (2c) gives the simultaneous
outer disk

$$
 \left|\rho+D_h W-\big(\rho_m+D_h[m_2+G(\rho_m-m_1)]\big)\right|
 \le |1+D_hG|\epsilon_\rho+|D_h|\sigma .
$$

Here the complex $D_h$ represents the planar similarity in (2c).
For a varying cell add $\sup|D_h-D_{\rm ref}|\sup|W|$ to the
bound evaluated at $D_{\rm ref}$. Use only valid projections when
the division is unresolved. These are necessary restrictions on a
label. They may tighten its forecast without changing its input,
handoff, or the requirement to intersect with the stored prediction.
The disk is an outer bound since the two terms can share error.

### Direct projection on a separating normal

Take the same fixed ellipsoid and fix disk. Write $r=\sqrt{S_{11}}>0$,
$D=D_h$, $p=m_1+Dm_2$, $C=1+DG$, $a=r|C|$, $b=|D|\sigma$.
A triangular square root gives exactly

$$
 \rho=m_1+ru,\quad W=m_2+rGu+\sigma v,\quad
 |u|^2+|v|^2\le1 .
$$

For the companion ellipsoid above, the change $W=gW_L$ gives
$m_1=\bar\rho$, $m_2=g\bar W_L$, $r=r_\rho$,
$G=g(\alpha+ik)$ and $\sigma=g\sigma_P$, with $D_h=D_{b_h}/g$.
The two forecasts share a map, each with its own error bound.

For a unit normal $n$ use $\langle n,z\rangle=\Re(\bar n z)$.
If $a>0$, put $x=\langle n,Cru\rangle/a$. The fix implies

$$
 d=\langle n,C(\rho_m-m_1)\rangle,\qquad
 I=[-1,1]\cap[(d-|C|\epsilon_\rho)/a,(d+|C|\epsilon_\rho)/a].
$$

Since $x\in I$ and $|v|\le\sqrt{1-x^2}$, the projected center
is bounded below by $\langle n,p\rangle+ax-b\sqrt{1-x^2}$.
Minimizing this convex expression on a nonempty interval gives

$$
 x_*=\Pi_I\left(-a/\sqrt{a^2+b^2}\right),\qquad
 L(n)=\langle n,p\rangle+ax_*-b\sqrt{1-x_*^2}.
$$

The unrestricted minimizer follows by Cauchy–Schwarz, including $b=0$.
When $C=0$ the position term vanishes and $\langle n,p\rangle-b$
suffices. For $S_{11}=0$ the position is fixed and the direct disk
suffices. An empty exact interval excludes the cell. An unresolved
intersection or division must retain a valid outer bound.

Removing the interval cut gives the direct disk lower support.
On the interval $ax\ge d-|C|\epsilon_\rho$ and the other term is at
least $-b$, giving the radar disk lower support. Thus $L(n)$ dominates
both for this same ellipsoid. If $\rho_m=m_1$, choosing
$u=x_*\bar C n/|C|$ and, for $D\ne0$,
$v=-\sqrt{1-x_*^2}\,\bar D n/|D|$ attains the bound when $C\ne0$.
For $C=0$ take $u=0$ in the concentric case. An eccentric disk can
constrain the discarded transverse coordinate. No claim of equality
extends to additional physical constraints or a union of motion cells.

For a cell with half-widths $\delta_b,\delta_o$, set $\tau=\lambda h$
and $\sigma_h=\int_0^\tau[1+bs]_+\,ds$ at its nominal normalized
acceleration $b$ from (2c). The positive part is 1-Lipschitz, so the
arc variation is at most $\tau^2\delta_b/2$, even across a stop.
Vary the integration limit first and the turn rate on the nominal arc
second. Since $|e^{i\theta}-e^{i\phi}|\le|\theta-\phi|$,

$$
 \sup|\Delta D|\le(\tau^2\delta_b+\sigma_h^2\delta_o)/2 .
$$

Subtract this bound times $\sup|W|$ from $L(n)$. Take the
minimum over the cells and include the stationary fix projection
on an absorbed branch. Add the least projected rotated corner and
subtract the greatest projected ego corner including pose error.
Take the larger endpoint bound at a common dual normal only when
both bounds hold on the entire entry set. To use the sharper radar
projection, retain its joint restrictions in that set and transport
them with the same label and clock. If only a box survives, use its
full support. For example, along a unit diagonal the minimum over
the unit disk is $-1$ while its bounding square permits $-\sqrt{2}$.

### Propagation of the joint history shape

For $e_z=(z_j-\mathcal Z_j)_{j=1}^4$, let $N$ have ones on the first subdiagonal
and zeros elsewhere. Write $A_z=\lambda(N-I_4)\otimes I_2$ and
$J_z=I_4\otimes J$. Subtracting the two stacks gives

$$
 \dot e_z=(A_z-rJ_z)e_z+
   \underbrace{\lambda e_1 n_\rho^c-\mathbf1(\hat v-v)-\delta r\,J_z z}_{d_z}.
$$

Choose a positive rate $\mu$ and a symmetric $G\succeq d_zd_z^\top$
uniformly. Choose $G$ and $P_z(0)\succeq e_z(0)e_z(0)^\top$
commuting with $J_z$. For example, a rank-one bound $aa^\top$
can be enlarged to $\mathcal Q(a)=aa^\top+(J_z a)(J_z a)^\top$.
Then
$\dot P_z=A_zP_z+P_z A_z^\top+\mu P_z+G/\mu$
preserves commutation. Consequently
$-rJ_zP_z+rP_zJ_z=0$. By
$d_z e_z^\top+e_z d_z^\top\preceq\mu e_z e_z^\top+G/\mu$,
the difference $P_z-e_z e_z^\top$ satisfies a matrix differential
inequality with drift $A_z-rJ_z+\mu I_8/2$ and nonnegative
forcing. Variation of constants preserves positive semidefiniteness.
This reference also bounds the shared memory after a braking stop.
For example, with admission position error at most $\epsilon$,
the travel bound gives
$|e_{z,j}|\le\epsilon+V_{\max}j/\lambda+
A_{\max}j(j+1)/(2\lambda^2)$ when all rows start at the measured
position. This follows by integrating $V_{\max}\tau+A_{\max}\tau^2/2$
against the unit-mass kernel. For an initialization shift $d$, the
shape $2(P_z+\mathcal Q(d))$ covers the shifted error by Young's inequality.
No point inversion is required for these inequalities.

The same argument applies to sampled transport and a radar chord.
Use complex coordinates, $F(s)=\exp(\lambda(N-I_4)s)$,
$k(s)=\lambda F(s)e_1$ and $m=4$. With the travel terms
$t_j=V_{\max}j/\lambda+A_{\max}j(j+1)/(2\lambda^2)$ an initial
shape is $2(\epsilon^2\mathbf1\mathbf1^*+m\operatorname{diag}(t_j^2))$.
Indeed $|\sum_j q_j d_j|^2\le m\sum_j|q_j|^2t_j^2$ for errors
$|d_j|\le t_j$ and a common admission error contributes
$\epsilon^2|q\mathbf1|^2$ before applying Young's inequality.
For a known stack shift $d$ take $2(P_z+dd^*)$ in complex form.

Let $h>0$, $\mu=\lambda/2$, $\alpha=\exp(\mu h)$. A common rotation
leaves a Hermitian shape invariant. If translation error is bounded
by $u$ and the rotation chord error by $v$ with known lever stack $l$,
their sum lies in the shape $Q=2(u^2\mathbf1\mathbf1^*+v^2ll^*)$.
Splitting row supports with weights $\alpha^{-1},1-\alpha^{-1}$ gives
$P_{\rm tr}=\alpha P_z+Q/(1-\alpha^{-1})$, or $P_z$ for exact transport.

In the new frame suppose the input interpolation error $\eta$ is
bounded by $E$ over the sample. The larger endpoint radius plus
$A_{\rm xy}h^2/8$ suffices when velocity is absolutely continuous
and the acceleration norm is at most $A_{\rm xy}$ almost everywhere.
Then $e_z^+=F(h)e_{\rm tr}+\int_0^h k(s)\eta(h-s)\,ds$. For every
row $q$ the squared convolution support is bounded by
$(1-\alpha^{-1})E^2\int_0^h e^{\mu s}|qk(s)|^2\,ds/\mu$ by
Cauchy–Schwarz with weight $\mu e^{-\mu s}$. A second split yields

$$
 P_z^+=\alpha F(h)P_{\rm tr}F(h)^*
       +\frac{E^2}{\mu}\int_0^h e^{\mu s} k(s)k(s)^*\,ds .
$$

The formula also covers a braking stop inside the sample. The incoming
arc and constant outgoing pose meet at zero velocity. Both memory
stacks are continuous, so $P_z$ needs no jump inflation. Only the
conditional state readout jumps as described above. A stationary
forecast uses the reached pose with zero displacement. Applying the
moving readout identity to a fictitious constant past would lose the
braking history. These are conditional coverage statements requiring
valid transport bounds, interpolation bounds and branch retention.

### From a filter state to a position constraint

The exact posterior is useful for specifying coverage. Computing it
would require intersecting a continuum of observations. Moreover, an
observer driven by those observations cannot remove any member of
that exact posterior under the stated bounds. Its role is to retain
information lost when a finite representation encloses the posterior.

For fixed motion the target position enters the three rows through
a single block column $L_\rho$. Write $X=j+L_\rho\rho$ with

$$
 j=\operatorname{col}(0,Ud,a_*d),\qquad
 L_\rho=\operatorname{col}(I_2,-\omega J,-\xi J).
$$

After absorption take $j=0$, $\omega=\xi=0$, $Z=B$ and the
post-jump radius. Define

$$
\begin{aligned}
 w&=T_3(Z-j),\qquad
 b_\rho=T_3 L_\rho=\begin{bmatrix}
 I_2\\-2I_2-\omega J\\ I_2+(\omega-\xi)J
 \end{bmatrix},\\
 b_\rho^\top b_\rho&=m_\rho I_2,\qquad
 m_\rho=6+\omega^2+(\omega-\xi)^2,\\
 c&=b_\rho^\top w/m_\rho,\qquad
 \Delta_\rho=R_3^2-\|w-b_\rho c\|^2 .
\end{aligned}
\tag{3b}
$$

The two columns are perpendicular and equally long because
$J^\top=-J$ and $J^\top J=I_2$. Since $b_\rho^\top(w-b_\rho c)=0$,
the Pythagorean identity gives
$\|T_3(Z-X)\|^2=\|w-b_\rho c\|^2+m_\rho|\rho-c|^2$. A negative
$\Delta_\rho$ excludes the motion. Otherwise the **exact section of
the transformed error ball** is

$$
 |x-(p_E+R_E c-d_\chi(t-a))|\le\sqrt{\Delta_\rho/m_\rho}.
\tag{3c}
$$

On a moving branch this is the conditional section above, with
$c=c_0(W_L)$ and
$\Delta_\rho=\Delta_T-(\nu/m_\rho)|W_L-\bar W_L|^2$ using
$\nu=(g-2\ell)^2+(g-\ell)^2+g^2$. The projection and the fixed-motion
sections use one error budget. This is a constraint in the same
coordinates as (2b). It needs no
point inversion, division by speed or choice of a root of $r_T$.
At zero radius it can give a singleton. A braking target keeps the
displacement and heading reached at its own stop. The companion
bound alone suffices here. A valid additional moment shape can
supply another constraint.

### A causal comparison on one observation interval

Use locally finite decision times with $t_0=a$. Motion, observer error
and clearance are bounded over continuous time. Cover a compact
admission prior by finitely many labelled cells. One cell stores a
box $Y$ for current ego and actuator states, persistent parameters
and biases, a box $K$ for **admission** target motion (including
heading and mode), a planar box $P$ for $x$, radii $R_2,R_3$
and, on moving branches, $R_{12}$ or a covering joint shape. Retain
physical restrictions and correlations by label. A cell can cover a
continuum of motions. Never interpret its center as the only motion.

Initialize the measured filters from known data, for example
$b=\operatorname{col}(p_m,0)$, $m=0$, $z_j=\rho_m$ for all four stages and any unit
$\hat s$. Use a common causal bias compensation and enclose its residual
in each cell. Evaluate upper bounds on
$\|T_2(b+R_E m-X_E)\|$ and $\|T_3(Z-X)\|$ using (2a) and (3b).
These initialize $R_2,R_3$. On moving branches evaluate
$[\|E_{12}\|]$ on the same prior for $R_{12}$.
Apply the admission sensor and observer
tests below with $R_n^-=R_n$. Use the stopped convention for an initially absorbed
member. The angular prior can be the whole circle.

On $[t,t+\delta]$ first enclose the **incoming** cell under the
applied command, before any endpoint tests. The ego field is independent
of $x$. The target uses (1) at absolute age, splitting possible modes
or bounding their union. Advance the shared measured filters. Require
bounds on the actual driving signals and their errors over this
interval. For example, for a held position observation the error is
at most its error at capture plus the elapsed time times a speed bound
for that output. For radar one may use $V+|v|+|r||\rho|$ by (2).
Apply the same principle to gyro and acceleration with valid variation
bounds, splitting at command jumps. A bound at the sample alone does
not bound an interpolant. Include integration errors in filter
enclosures. The continuous measurement model remains sufficient.

Write $[f]$ for any computable upper bound on a real quantity over
these incoming enclosures and the interval. Suppress the cell index.
Since $\|T_2 L_2\|=\sqrt{5}$ and $\|T_2 e_2\|=1$, the ego forcing satisfies

$$
 \|T_2d_2\|\le\bar d_2=\sqrt{5}\lambda_E\epsilon_p+
 \epsilon_a/\lambda_E+\epsilon_r[\|T_2m\|].
$$

For constant upper inputs put
$P_n(s)=e^{-\alpha_n s}R_n+(1-e^{-\alpha_n s})\bar d_n/\alpha_n$,
where $R_n$ is the incoming radius. Then $R_2^-=P_2(\delta)$ and
$R_2^{\max}=\max(R_2,R_2^-)$. A chord bound
$\zeta_E=[|\hat s-s_E|]\le2$ follows from the predicted heading arc
and the measured estimate, using 2 if unresolved. Since $\|\hat R_E-R_E\|_2=|\hat s-s_E|$, rotating $e_{E,2}$ to body axes gives

$$
 |\hat v-v|\le E_v=\lambda_E\big(\sqrt{2}\,R_2^{\max}+[|b_2|]\zeta_E\big).
$$

The position column $b_\rho$ in (3b) also maps the single ego velocity
error into all three target rows. Group each input before taking norms,

$$
 T_3d_3=\lambda_T A_\rho n_\rho^c-b_\rho(\hat v-v)-\delta r\,JT_3Z,
 \qquad A_\rho=(T_3L_3)\otimes I_2+\omega(T_3e_1)\otimes J .
$$

Here $T_3L_3=(3,-3,1)^\top$ and $T_3e_1=(1,-2,1)^\top$.
The mixed terms in $A_\rho^\top A_\rho$ cancel by skew symmetry.
Thus $A_\rho^\top A_\rho=(19+6\omega^2)I_2$ and
$b_\rho^\top b_\rho=m_\rho I_2$. Each channel has the same gain
in every direction. The triangle inequality between channels gives

$$
 \|T_3 d_3\|\le\bar d_3=
 \left[\lambda_T\sqrt{19+6\omega^2}\,\epsilon_\rho+
 \sqrt{m_\rho}\,E_v+\epsilon_r\|T_3 Z\|\right].
 \tag{3d}
$$

For fixed filter values each term is a norm of an affine map of
$(\omega,\xi)$ times a nonnegative constant. The sum is convex, so
its maximum on a rectangle occurs at a corner. Enclose these corner
values over the incoming interval and include $(0,0)$ after absorption.
For the same parameter bounds, the triangle inequality shows that
each gain is at most the sum of the gains of its separate terms.
One may further tighten $E_v$ by taking its minimum with
$[|\hat v-v|]$ from the predicted ego box. No bound uses an unknown true error
or the posterior under construction. An unverified lateral cue can
be omitted. A large heading uncertainty weakens the target test.

Propagate $R_{12}$ on moving branches by the same exponential
comparison with rate $\lambda_T/2$ and its own forcing. Since
$kh_j=\omega-j\xi$, its gains and readout norms are also convex
in the turn coordinates. If a cell includes possible stops, apply
this additional test only to the moving part. If the modes cannot
be separated, retain their union.

If a moving member can stop anywhere in this interval, set
$A_J=\max(1,\|T_3\Pi T_3^{-1}\|)$ and
$J_*=[\|T_3(B-\Pi Z^-)\|]$ over possible jumps. Otherwise take
$A_J=1$, $J_*=0$. A uniform endpoint radius is

$$
 R_3^-=A_J P_3(\delta)+J_* .
\tag{3e}
$$

At a stop time $s$ the jump acts on $P_3(s)$. Subsequent decay
multiplies the additive term by at most one. Multiplying even the
post-stop forcing by $A_J\ge1$ gives (3e), which also covers
nonstopping members. There is at most one jump per physical history.
Here the superscript on $R_n^-$ means before endpoint conditioning,
including any jump at the endpoint.

### Two positions constrain one turn

In a common inertial frame take two target positions separated by
$\tau>0$. Their difference $\Delta p=p_T(t)-p_T(t-\tau)$ cancels the
admission translation in (2a). Integrating the identity from Section 2
gives $d_I(t)-d_I(t-\tau)=\kappa J\Delta p$. Let $s$ be the distance
traveled and $\theta=\kappa s/2$ the signed half-angle. By (1),

$$
 \Delta p=s\,\operatorname{sinc}(\theta)R(-\theta)d_I(t).
$$

This also holds after a braking stop with the reached course held
fixed. Suppose a bound $|\kappa|s\le\bar\phi\le\pi$ covers the whole
arc. For $l=|\Delta p|>0$ the same angle determines both course and travel,

$$
 \sin\theta=\kappa l/2,\qquad
 \gamma(t)=\operatorname{ang}(\Delta p)+\theta\pmod{2\pi},\qquad
 s=l/\operatorname{sinc}(\theta).
$$

Enclose the length by $L=[l_-,l_+]$, the bearing by an arc $C$,
and the curvature by $K_\kappa$. Include the errors in transporting
both observations to the same axes and origin. Since sine is monotone
on the half-angle interval, all compatible angles lie in

$$
 \mathcal H=[-\bar\phi/2,\bar\phi/2]\cap
 \arcsin\big((K_\kappa L/2)\cap[-1,1]\big).
$$

For nonempty $\mathcal H$ set $h_-=\min_{\theta\in\mathcal H}|\theta|$,
$h_+=\max_{\theta\in\mathcal H}|\theta|$.
The sinc function decreases with $|\theta|$ there, so

$$
 \gamma(t)\in C+\mathcal H\pmod{2\pi}\quad(l_->0),\qquad
 s\in\left[\frac{l_-}{\operatorname{sinc}(h_-)},
           \frac{l_+}{\operatorname{sinc}(h_+)}\right].
$$

For the same inputs this interval for $\theta$ is contained in the
one from the yaw rate alone. It can shrink both the course arc and
the travel interval. On a still-moving history $s/\tau=V(t)-A\tau/2$.
This gives a linear constraint on speed and acceleration. A stopped history keeps
its own stopping time and reached pose. A chord compatible with zero
length supplies no bearing. If a turn beyond $\pi$ remains possible,
omit this inverse test and keep the forward model. An unresolved
intersection must retain all alternatives, including both components
of a disconnected circular intersection. These are consequences of
the same measurements as (2b) and can recover restrictions lost in
a finite cover without introducing a new measurement.

### The first prediction is the next prior

Write $F$ for the union of the retained cells. Include the admission
variables in the state, transported unchanged, and interpret each cell
at its current time by (2a). The accepted plan already provides
a cover $D_1$ of the successors $\Phi_\delta^u(F)$ under its
first segment. After earlier updates a fresh propagation
$D_{\rm in}=Y^-\times K\times P$ from the current cell may be
tighter. Keep both in the update

$$
\begin{aligned}
 \Phi_\delta^u(F)&\subseteq D_1\cap D_{\rm in},\\
 F^+&=D_1\cap D_{\rm in}\cap C_{\rm sens}\cap C_{\rm obs}
             \subseteq D_1 .
\end{aligned}
\tag{3f}
$$

Here and below take intersections within matching labels and the
union over alternatives. In particular the immutable coordinates
$K,P$ cannot widen on a shift. The last two factors are the finite
outer tests below. At admission use the prior cover for both predictions.

1. Use the generating input and the same persistent biases to test
   the joint sensor residual. Intersect the predicted ego box with the gyro
   and GNSS intervals and the ego observer constraint. For example,
   with $a_j=\|e_j^\top T_2^{-1}\|R_2^-$ the two row projections are
   $|p_E-b_1-R_E m_1|\le a_1$ and
   $|v-\lambda_E(R_E^\top b_2+m_2)|\le\lambda_E a_2$.
   The first also gives a heading cut
   $|p_m-b_1-R_E m_1|\le\epsilon_p+a_1$. For $m_1\ne0$ this
   intersects the predicted unit arc with a disk centered at
   $\mathcal F(m_1)^\top(p_m-b_1)/|m_1|^2$ of radius $(\epsilon_p+a_1)/|m_1|$.
   With $m_1=0$ it gives no heading information.
2. On a moving branch first exclude any turn section proved
   incompatible throughout with the first-pair test or the weighted
   test $F_\phi(k)\le (R_3^-)^2$, or by disjoint outer position disks.
   The position cuts have the form
   $|x-(p_E+R_E y-d_\chi)|\le r$. For the radar marginal use
   $(y,r)=(y_\rho-\eta_\rho,\epsilon)$ and for the observer use
   $(c,\sqrt{\Delta_\rho/m_\rho})$ from (3c) with $R_3^-$.
   Include $(c_{12},\sqrt{\Delta_{12}/m_{12}})$ with $R_{12}^-$
   for the same moving hypothesis when using the scalar comparisons.
   In the product already restricted by $D_1\cap D_{\rm in}$,
   enclose each inertial center in $C_i$ and its radius by $r_i^+$.
   For the position box $P$ of that intersection the update is

   $$
    P^+=P\cap\bigcap_i
                     (C_i+[-r_i^+,r_i^+]^2).
   \tag{3g}
   $$

   Use upper bounds on the budgets and positive lower bounds
   on their respective weights. A strictly negative upper bound excludes the branch.
   For correlated errors keep the joint test or use valid marginals.
   The cuts share data and require no independence assumption.
   Within the same label the chord constraint above can also restrict
   the motion variables. Every compatible history obeys it by (1).
   Enclose a union of alternative modes inside its parent or retain
   separate children. Never intersect mutually exclusive alternatives.
3. On the retained boxes $Y^+,K^+,P^+$ repeat the initialization
   bounds and take $R_n^+=\min(R_n^-,[\|T_ne\|]_{\rm retained})$
   and $R_{12}^+=\min(R_{12}^-,[\|E_{12}\|]_{\rm retained})$
   wherever the moving comparison is used.
   These are the incoming radii for the next interval. The retained
   heading and speed ranges also return to (3d). Thus the cuts and
   the comparison feed each other without an implicit equation.

These operations use outward enclosures. An undecided inequality
leaves its input box intact. For example, on a smooth flow slice of
length $s$, a box $D$ with $Y+[0,s]f(D,u)\subset\operatorname{int}D$
encloses the path by first exit, and $Y+s f(D,u)$ encloses the endpoint.
Use the input range on the slice. The same argument applies to the
measured filters with bounded driving data. Failure to enclose a flow
cannot exclude a motion. Use an existing valid cover or report loss
of the bound. An empty family signals inconsistency.

**Theorem (Coupled observer error and joint coverage).** Denote (2b)
by $\Theta_t^{\rm ex}$. Assume covering initial cells and radii, valid
dynamics and sensor bounds, outward enclosures and the first inclusion
in (3f). Each compatible history has a retained cell with
$\|T_2e_E\|\le R_2$, $\|T_3e_T\|\le R_3$ and
$\|E_{12}\|\le R_{12}$ on moving branches using the pair bound.
Its velocity error on the
next interval is bounded by $E_v$ used in (3d), and

$$
 z_{\rm true}(t+\delta)\in\Theta_{t+\delta}^{\rm ex}\subseteq F^+\subseteq D_1 .
\tag{3h}
$$

**Proof.** Follow the history from its initial cell. The ego comparison
bounds the velocity row and the predicted arc bounds the heading
contribution in (3d). This bounds both target forcing terms before
conditioning. The pair comparison applies until a stop. For the
shape alternative, the two row tests follow from the common
history enclosure and the fix bound.
Equation (3e) covers every possible stop time. Hence the history passes
the observer tests, including (3c), and its persistent biases pass the
sensor test. Both predictions contain its image. Both arguments in the
minimum for each new radius bound the retained error, closing the
induction. The last inclusion follows from (3f). $\square$

This statement concerns the computed sets. For the exact family,
write $\mathcal X_t(h;u)=\Phi_h^u(\Theta_t^{\rm ex})$ and
$(\mathsf S_\delta u)(h)=u(h+\delta)$. Every surviving admission
pair was possible before the prefix by (2b). Flow composition gives

$$
\begin{aligned}
 z_{\rm true}(t+\delta)&\in\Theta_{t+\delta}^{\rm ex}
                               \subseteq\mathcal X_t(\delta;u),\\
 \mathcal X_{t+\delta}(h;\mathsf S_\delta u)&\subseteq\mathcal X_t(h+\delta;u).
\end{aligned}
\tag{4}
$$

Below $\Theta_t$ denotes the exact family or any family satisfying
(4) with the same flow. In general $F^+\not\subseteq\Phi_\delta^u(F)$.
The enclosure in (3f) may contain unreachable states. Section 5
proves the finite controller's shift directly from $F^+\subseteq D_1$.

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

For a common input $u$, define the worst compatible clearance

$$
 G_t(h;u)=\inf_{z\in\Theta_t}g(\Phi_h^u(z)).
\tag{6}
$$

### One normal for all compatible positions

Fix $\chi$, the common input $u$ and the forecast time $\tau=t+h$.
By (2a), the rectangles meet when $p_E+R_E e=x+d_\chi(\tau-a)+R_T c$
for some $e\in B_E$, $c\in B_T$. Equivalently $x$ lies in the polygon

$$
 Z_\chi=p_E-d_\chi(\tau-a)+\big(R_E B_E\oplus(-R_T B_T)\big)
$$

with poses evaluated at $\tau$. Put $Z=Z_\chi$ and
$\ell_n(x)=\langle n,x\rangle-h_Z(n)$. By rigid motion invariance
of (5), the signed clearance is $\max_{|n|=1}\ell_n(x)$.
For a fixed motion let $\mu_\chi,r_\chi$ denote the center and radius
in (3c) at the decision time. For every surviving $x$ in this disk
and every unit $n$,

$$
 g(\Phi_h^u(z_t(\chi,x)))\ge
 \langle n,\mu_\chi\rangle-h_{Z_\chi}(n)-r_\chi .
$$

The least projection over the disk occurs at $\mu_\chi-r_\chi n$.
Ego velocity uncertainty enters both $R_3$ and $R_{12}$.
For either conditional disk the radius gives the exact projection
loss over that disk.
Intersecting with other constraints can reduce the loss. An outer
box can extend beyond the disk and needs its own bound as in (10c).
By (3h), along the proposed input the actual clearance is at least
$G_t(h;u)$, which is at least $\inf_{z\in F}g(\Phi_h^u(z))$ for
$\Theta_t=\Theta_t^{\rm ex}$.

For a nonempty closed position set $A$, compare

$$
 M_Z(A)=\min_{x\in A}\max_{|n|=1}\ell_n(x),\qquad
 S_Z(A)=\max_{|n|=1}\inf_{x\in A}\ell_n(x).
\tag{6a}
$$

In $M_Z$ the normal may depend on $x$. In $S_Z$ one normal serves
all of $A$, so $S_Z\le M_Z$. The inner maximum in $M_Z$ is convex,
$1$-Lipschitz and bounded below by $|x|-\max_{z\in Z}|z|$. Thus its
minimum exists even on unbounded closed sets. The infimum in $S_Z$
equals $-h_A(-n)-h_Z(n)$. It is upper semicontinuous on the unit
circle and may be $-\infty$.

**Proposition (Conditional signed clearance).** Let
$X=X_t(\chi)=\bigcap_i\mathcal C_i$ be a nonempty intersection of
closed convex position constraints. Then

$$
 M_Z(X)=\max\big\{S_Z(X),\ \sup_i M_Z(\mathcal C_i)\big\}.
\tag{6b}
$$

If $M_Z(X)>0$, then $S_Z(X)=M_Z(X)$.

**Proof.** Both terms are lower bounds. For $b<M_Z(X)$ the constraints
$\mathcal C_i$ together with the half-planes $\{\ell_n\le b\}$ for
all unit $n$ have empty intersection. The four coordinate directions
bound a compact box, possibly empty. The open complements of the other
sets cover this box, so a finite subfamily suffices even for continuous
observation histories.

By [Helly's theorem in the plane](https://homepages.math.uic.edu/~suk/helly.pdf)
(Matoušek, Theorem 1.3.2), at most three sets already have empty
intersection. Indeed, in a minimal finite such family choose for each
member a point common to all the others. Four chosen points would be
affinely dependent. Splitting the dependence by sign and normalizing
gives one point as convex combinations of two disjoint groups. For
each member at least one combination uses only points in that member,
contradicting emptiness.

At least one of the three or fewer sets is a half-plane since the
$\mathcal C_i$ share a point. If at most one position constraint occurs,
then $M_Z(\mathcal C_i)>b$ for that constraint, or for any one if none
occurs. Otherwise two constraints and one half-plane occur. Every
$x\in\mathcal C_i\cap\mathcal C_j$ satisfies $\ell_n(x)>b$ for the same
$n$, so $S_Z(X)\ge S_Z(\mathcal C_i\cap\mathcal C_j)\ge b$.
Letting $b$ increase to $M_Z(X)$ proves (6b).

For positive clearance take a closest pair $x_*\in X$, $z_*\in Z$
and set $n=(x_*-z_*)/|x_*-z_*|$. Differentiating squared distance
along feasible segments from each point gives

$$
 \langle n,x-x_*\rangle\ge0\ge\langle n,z-z_*\rangle
 \qquad(x\in X,\ z\in Z).
$$

Thus $\inf_X\ell_n=|x_*-z_*|=M_Z(X)$. $\square$

The proof allows $S_Z(X)$ in (6b) to be replaced by
$\sup_{i,j} S_Z(\mathcal C_i\cap\mathcal C_j)$. It also gives
$M_Z(X)=\sup_{i,j} M_Z(\mathcal C_i\cap\mathcal C_j)$, allowing $i=j$.
A finite family attains the supremum. The pair can change with
$\chi,h,u$. Joint consistency and future updates still require the
full intersection.

The individual term matters in overlap. For a disk $X$ of radius
$r>0$ centered at a vertex of a rectangle $Z$ with both sides longer
than $2r$, each projection loses one radius. The vertex admits a
supporting normal, so $S_Z(X)=-r$. Depth $d$ requires displacement
by at least $d$ along each inward axis. The inward diagonal attains
this limit, so $M_Z(X)=-r/\sqrt2$.

### Terminal continuation

At handoff both commands are zero, $u_f=0$. Let $\mathcal A_f$ be the
states admitting that handoff and a unique admissible zero-input
trajectory for all future times, including actuator constraints.
For a fixed design clearance $d_*>0$, define

$$
 K_f=\{z\in\mathcal A_f:g(\Phi_h^0(z))\ge d_*
                                      \text{ for all }h\ge0\}.
\tag{7}
$$

Since $\Phi_h^0\Phi_s^0=\Phi_{h+s}^0$ and admissibility passes to
suffixes, $\Phi_s^0(K_f)\subseteq K_f$. This
continuation assumes a realizable zero command and coverage by the
terminal model, including the target law and absorbing stop.
If a simpler terminal model is used, we assume its handoff set
maps into admissible physical states and that its continuation
preserves this relation and the clearance for every compatible
state. Section 6 constructs an invariant subset for the stated rolling dynamics.

## 5. A barrier for the stored maneuver

Fix a common handoff bound $T>0$ and design clearance $d_*>0$ for the entire encounter. Write $\mathcal U_t(T)$ for the common admissible inputs on
$[0,\infty)$ for which some $H\in[0,T]$ satisfies

$$
 \mathcal X_t(H;u)\subseteq K_f,\qquad u(h)=0\quad(h\ge H).
$$

State, tire and actuator constraints include the initial and terminal
input transitions for every compatible state. By terminal invariance,
this extension has the same feasible prefixes on $[0,T]$ as the
condition $\mathcal X_t(T;u)\subseteq K_f$ with admissible
handoff at $T$.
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
 J_{\rm nom}(u)=\int_0^T\|u(h)-\bar u_t(h)\|_{W_u}^2\,dh,\quad W_u\succ0 .
\tag{8a}
$$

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
The shift $\mathsf S_\delta u$ is zero from $[H-\delta]_+$ onward.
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

### The observer and the PCBF use the same prediction

A finite controller can enforce the budget without evaluating (2b)
or assuming (4) for boxes. Write one certified interval as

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
are finite covers as in (3f). In particular, the next interval must
be verified from **all** of its entry cover, including any excess
introduced by enclosing the preceding flow. This condition makes
the interval certificates compose.

**From a cell to a clearance bound.** For a unit inertial normal
$n$, the least projection for a fixed motion and position box $P$
is $-h_P(-n)-h_{Z_\chi}(n)$ by (6a). For a whole cell $j$ and
interval $I$ enclose each target minus ego corner difference
$x+d_\chi+R_Tc_\ell-p_E-R_Ee_k$ using the propagated $Y$, admission
motion $K$ and retained $P$. A box with center $q$ and half-widths
$r_1,r_2$ gives the lower projection
$\langle n,q\rangle-r_1|n_1|-r_2|n_2|$. Minimize over corner
pairs to get $b_{j,I}(n)$, or use (15). A sufficient common density is

$$
 \xi_I\ge0,\qquad |n_{j,I}|=1,\qquad
 b_{j,I}(n_{j,I})+\xi_I\ge d_*\quad\text{for every }j.
\tag{10c}
$$

The unit dual variables range over the entire circle. This is a
sufficient check on a plan for (5)–(8a). By (5) it
bounds the pointwise worst deficit even if the worst label changes
inside $I$. Taking a maximum after integration over separate labels
could miss such switches. Sharing a direction over a cell and time
interval can be conservative even under (13).

**Closed-loop law.** Store the measured filters, labelled cells and
radii, and a certified chain starting at $F\subseteq D_0$. Require
$\sum_i\delta_i=H\le T$ and $D_N\subseteq K_f$ with a common
admissible handoff. For example, Section 6 supplies a sufficient
invariant subset by the rolling inequalities and a lower bound on
(17) for every member. An inconclusive tail bound cannot certify
handoff. Append the invariant self-transition
$K_f\xrightarrow[\delta]{0,\,0}K_f$ for any $\delta>0$.
One may carry a certified invariant subset instead. After handoff
store that membership with the current boxes. Intersecting the
boxes with this inherited condition needs no new infinite rollout.
Use the whole boxes for new proposals if necessary.

Require nonnegative densities and positive segment durations.
With current time and labels understood, define
$\mathcal V_{\rm cert}(F,T)$ as the infimum of the integrated
common density over these chains. For (10c) the area is
$\sum_I|I|\xi_I$. The chain covers $\Theta_t^{\rm ex}$, so
$\mathcal V(\Theta_t^{\rm ex},T)\le\mathcal V_{\rm cert}(F,T)$.
The interval bounds and terminal test can increase this upper value.

### The stored-plan barrier and the optimal values

**Theorem (Stored maneuver).** Under (3h), admissibility under
restriction, continuous footprint motion and a realizable invariant
handoff (7), take one certified chain at admission. Retain its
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

**Proof.** Apply the first segment, $\delta=\delta_0$. The new
measurements constrain the same admission position and (3h) gives
$\Theta_{t+\delta}\subseteq F^+\subseteq D_1$. Delete the first
arrow. Every remaining arrow retains its full entry set, so (10b)
and the terminal check still hold. The suffix fits any horizon
$T'\ge[H-\delta]_+$. At or after handoff use the invariant
self-transition. Thus search can fail without invalidating the plan.
Deleting a prefix removes area $I_\delta=\int_0^\delta\xi_t(h)\,dh$
and cannot raise the peak. Hence $B^-=B-I_\delta$, $Q^-\le Q$ and

$$
 V_s(F^+,\pi^-)+I_\delta
 =V_s(F,\pi)-\Lambda(s(\pi)-s^-)\le V_s(F,\pi).
$$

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

**Proof.** For a minimum-area chain, suffix feasibility gives
$\mathcal V_{\rm cert}(F^+,T)\le B^-=\mathcal V_{\rm cert}(F,T)-I_\delta$.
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

Suffix inclusion enforces (10). The pointwise common density dominates
every label density, so $\max_j\int\xi_j\le\int\max_j\xi_j$.
Restricting the chain to surviving labels can only lower its area and
peak when all remaining arrows and the handoff stay valid. Preserve
the same biases, motion and admission position within each label.
There is no extra area limit on a label or a transition into separation.

Compare $J_{\rm nom}$ on the full common interval in (8a). For a
constant command $U_i$ on a hold $I_i$ of length $\Delta_i$, put
$\bar U_i=\Delta_i^{-1}\int_{I_i}\bar u_t(h)\,dh$. Expand the square
using the zero continuation after handoff to get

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
$\dot B_{\rm rem}=-\xi$ almost everywhere. At updates $C$ is continuous.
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

### When a common normal preserves the optimum

Suppose the joint information state is represented by (2b) with
closed convex sections as in (6b). Take both infima only over
surviving motions $X_t(\chi)\ne\varnothing$. By (6) and (6a),

$$
\begin{aligned}
 G_t(h;u)&=\inf_\chi M_{Z_\chi}(X_t(\chi)),\\
 \widetilde G_t(h;u)&=\inf_\chi S_{Z_\chi}(X_t(\chi))\le G_t(h;u).
\end{aligned}
$$

The normal in $\widetilde G_t$ is optimized over the unit circle
separately for each $\chi,h,u$. Only the positions within one
section share it. Let $\widetilde D_t$ use $\widetilde G_t$ in (8)
with the same admissible plans, terminal set and continuation.

**Theorem (Exactness under separation priority).** Let $Q_t^{\rm ex}$
and $\widetilde Q_t$ be the respective peaks through handoff. Then

$$
 \{u:\widetilde Q_t(u)<d_*\}=\{u:Q_t^{\rm ex}(u)<d_*\}.
$$

The areas and peaks agree there. If this set is nonempty, the best
conditional common normal preserves the infimum and all minimizers
of $D_t+\Lambda\mathbf 1_{\{Q_t^{\rm ex}\ge d_*\}}$, including
the same nominal tie-breaker.

**Proof.** The minimax inequality gives $\widetilde Q_t\ge Q_t^{\rm ex}$.
Conversely $Q_t^{\rm ex}<d_*$ implies
$M_{Z_\chi}(X_t(\chi))\ge G_t\ge d_*-Q_t^{\rm ex}>0$ at each time
and for each surviving motion. Conditional signed clearance then
gives $S=M$. Taking infima gives equal clearances, areas and peaks.
If any such plan exists, its score is below $\Lambda$, whereas
all outside scores are at least $\Lambda$ in both formulations.
Thus only the common separated set matters, without requiring a
rate bound or attainment. Finite sampled directions or enlarged
sections need not preserve this result. $\square$

**Theorem (Exact clearance within a budget).** Fix a decision time $t$
and a finite $B$ for which some $u\in\mathcal U_t(T)$ has $D_t(u)\le B$.
Suppose $f(h)=c_t(h;u)$ is $L_g$-Lipschitz through handoff for every
such plan with the same $L_g$. The initial shortfall $q_0=f(0)$ is
independent of $u$. If

$$
 L_g B+q_0^2/2<d_*^2,
\tag{13}
$$

then $\{u:\widetilde D_t(u)\le B\}=\{u:D_t(u)\le B\}$ on
$\mathcal U_t(T)$ and the costs agree throughout this set. The primary
value, all primary minimizers and the nominal tie-breaker in (8a) are
unchanged.

**Proof.** For $D_t(u)\le B$ apply (12a) on $[0,h]$ and $[h,H]$.
Since $f(H)=0$, addition gives

$$
 2f(h)^2-q_0^2\le 2L_gD_t(u)\le 2L_g B .
$$

Thus $f(h)<d_*$, so every conditional clearance is positive.
Terminal continuation gives $G_t\ge d_*$ thereafter. By (6b)
$\widetilde G_t=G_t$ at every time. Outside the sublevel set,
$\widetilde D_t\ge D_t>B$, so no other plan can enter it. $\square$

One feasible plan supplies $B$ via its integrated upper bound. The
rate in (13) must cover every plan in the original budget through
handoff, beyond the executed prefixes and recovery intervals of (12).
At each new decision use full signed clearance unless exactness holds
there. The shift proof in (9) requires neither (13) nor convexity.
The vehicle control problem can remain nonconvex.

Zero initial budget preserves $d_*$ by continuity without a rate
assumption. A positive budget alone permits contact. The guarantee
covers the encounter while the model and sensing assumptions hold.
Confirmed departure ends the encounter. A later encounter requires
fresh admission.

## 6. Supporting bounds

These calculations give sufficient bounds for (6), (7) and (12)–(13).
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

This evaluates the full dual (5). Keeping only the face projections
can underestimate exterior distance near a corner.

### From conditional errors to vertex errors

Work in axes fixed at each initial ego pose. Common translation and
yaw errors cancel. At fixed $(b,o)$ use the rotation-symmetric
shape $P\succ0$ and the coordinates of (3a).
Fix a moving speed with $r_W=V/\lambda>|l_T o|$. Then
$\beta=\arcsin(l_T o/r_W)$ on the physical branch. For the initial
relative heading vector $s=R_{ET}e_x$, set $A_W=r_W R(\beta)$.
Then $W=A_Ws$ and the initial corner offset is
$R_{ET}c_\ell=\mathcal F(c_\ell)s$. Each target corner follows

$$
\begin{aligned}
 p_{T,\ell}(h)&=\rho_0+\Gamma_P W_0+u_\rho+C_\ell(h)s,\\
 C_\ell(h)&=(D_h-\Gamma_P)A_W+R(o\sigma_h)\mathcal F(c_\ell).
\end{aligned}
$$

This expression freezes at a predicted stop and never divides a
corner offset by speed.

**Lemma (Corner projections at fixed speed).**
Before additional physical restrictions, the convex hull of the
joint $(u_\rho,s)$ slice is
$$
\begin{aligned}
 |s|&\le1,\qquad |u_\rho|^2\le \alpha+2\chi_c^\top s,\\
 \alpha&=\frac{\Delta-\nu_P(r_W^2+|W_0|^2)}{m},
 \qquad \chi_c=\frac{\nu_P A_W^\top W_0}{m}.
\end{aligned}
\tag{14}
$$
Thus it gives the exact support of every affine corner projection.

**Proof.**
Expand $|A_Ws-W_0|^2$ using $|s|=1$ before relaxing the circle.
The displayed set is convex. At fixed $u_\rho$ any interior heading
in the unit disk lies on a chord of constant $\chi_c^\top s$. Both endpoints
are feasible unit headings. If $\chi_c=0$ any chord through the point
works. This proves the reverse inclusion.
$\square$

For unit $n$, the support of corner $c_\ell$ is
$\langle n,\rho_0+\Gamma_P W_0\rangle$ plus
$$
 \inf_{\lambda_c>0}\left\{\lambda_c \alpha+\frac{1}{4\lambda_c}
                  +|C_\ell(h)^\top n+2\lambda_c\chi_c|\right\}.
$$
Indeed, dualize the quadratic constraint in (14)
with multiplier $\lambda_c$. Maximizing over $u_\rho$ gives
$1/(4\lambda_c)$ and maximizing over the unit disk gives the Euclidean norm.
If $\alpha+2|\chi_c|>0$, strict feasibility gives equality by convex duality.
If $\alpha+2|\chi_c|=0$, then $u_\rho=0$ and the limit $\lambda_c\to\infty$ gives the
support. A negative sum excludes the slice. Every positive multiplier
gives an upper bound.
For uncertain parameters take an upper bound over all compatible
slices. Further physical constraints can reduce this support.
Already stopped targets retain all compatible poses. For singular
or unresolved sections one may use the following separate bounds.

Fix a nominal target center $\hat p_T(h)$ and heading $\hat\psi_T(h)$
in these axes. Each nonempty disk in (3a) contributes a
center error bound $|m_h-\hat p_T(h)|+R_h$. Take a uniform upper bound
$r_T(h)$ over all compatible pairs, including the distances to every
compatible stopped center and the images for singular cases. Let
$\omega_T(h)$ bound circular heading error using (2c) on
the same physical family and the retained headings at rest. With $w(\alpha)=2\sin(\min(\pi,\alpha)/2)$,
the target vertex $c_\ell$ has position error at most

$$
 a_\ell^T(h)=r_T(h)+|c_\ell|w(\omega_T(h)).
$$

For a lower projection along $n$, take the larger of the nominal
projection minus this allowance and the negative support along $-n$
whenever both cover the same family.

For the ego, collect body velocity, yaw rate, actuator states and
persistent parameters in a real vector $Y$ with field $f_Y$.
Let $e=Y-\hat Y$ and bound $\|e(0)\|\le e_0$. For the same input,
a uniform one-sided bound

$$
 e^\top(f_Y(Y,u)-f_Y(\hat Y,u))\le\alpha(h)\|e\|^2
$$

gives $\|e(h)\|\le e_0\exp(\int_0^h\alpha(s)\,ds)$ by differentiation
of the squared norm. On a smooth domain containing the connecting
segments, the mean-value formula permits any upper bound on
$\lambda_{\max}((A+A^\top)/2)$, $A=D_Y f_Y$. This bound must hold throughout the forecast. Let $b_v,b_r$ bound the velocity and yaw-rate errors
by projecting this ball and put $\omega_E(h)=\int_0^h b_r(s)\,ds$.
Integrating the difference of rotated velocities gives the allowance
for an ego vertex $e_j$,

$$
\begin{aligned}
 a_j^E(h)={}&\int_0^h\big(b_v(s)+|\hat v(s)|w(\omega_E(s))\big)\,ds\\
            &+|e_j|w(\omega_E(h)).
\end{aligned}
$$

### Clearance over an interval

In these axes write $D_{j\ell}=p_T+R_Tc_\ell-p_E-R_Ee_j$ for the
corner differences. Then (5) gives
$g=\max_{|n|=1}\min_{j,\ell}\langle n,D_{j\ell}\rangle$.
At both endpoints $m$ of $I=[a,b]$ let $b_m(n)$ be a continuous
lower bound on these projections for all pairs and motions. One may
subtract the upper ego projection from the lower target projection.

Assume absolutely continuous vertex velocities with
$|\ddot D_{j\ell}|\le M_I$ almost everywhere, uniformly over $\Theta_t$.
One may sum the rigid-body bounds $|\ddot p|+|c|(|\dot r|+r^2)$ for
the corresponding corners. Split at velocity jumps. Each projection
differs from its chord by at most $M_I(h-a)(b-h)/2$ by integration
of the second derivative bound. Thus throughout $I$,

$$
 G_t(h;u)\ge\underline G_I=
 \max_{|n|=1}\min_{m\in\{a,b\}}b_m(n)-M_I(b-a)^2/8 .
\tag{15}
$$

This gives $\xi_t=[d_*-\underline G_I]_+$ on each interval before
handoff. Sharing a direction across different motions or times can
underestimate clearance even when each motion is safe.

Let $n_H$ maximize the minimum endpoint projection in (15). Both
endpoint projections at $n_H$ are at least their minimum and
$s(1-s)\le1/4$ for $s\in[0,1]$. Therefore the pointwise chord
shortfall at $n_H$ is bounded by $[d_*-\underline G_I]_+$.
Whenever the pointwise minimum includes that direction, imposing
the same constant upper bound again leaves the density unchanged.

For nominal corner differences $\widehat D_{j\ell}(m)$ with endpoint
errors $a_m=\max_j a_j^E(m)+\max_\ell a_\ell^T(m)$ one can take
$b_m(n)=\min_{j,\ell}\langle n,\widehat D_{j\ell}(m)\rangle-a_m$.
Using the larger error at both endpoints gives the same bound as
taking the convex hull of the two nominal difference polygons and
subtracting $\varepsilon_I=\max(a_a,a_b)+M_I(b-a)^2/8$ from its
least projection before maximizing. The nominal chord has position
error at most $\varepsilon_I$ since the projection bound holds in
all directions.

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
maximum corner radii and $\dot p_T=\Omega=0$ at an absorbing stop.
Any trial rotation gives an upper bound. A common rigid rotation
contributes zero at its own angular rate.

For an interval of length $\delta$ with the acceleration bound
$M_I$ in (15), let $\widehat D_m$ denote
the nominal vertex differences at $m=a,b$. For each pair let $U$ be a
constant velocity with $|\dot D-U|\le E$ throughout the interval.
A sufficient rate for each fixed $\omega$ is
$$
 L_I(\omega)=\max_{j,\ell,\,m\in\{a,b\}}|U-\omega J\widehat D_m|
          +E+|\omega|\varepsilon_I .
$$
Here $U,\widehat D_m$ carry the suppressed indices $j,\ell$.
The nominal chord interpolates the endpoint terms and its position
error is at most $\varepsilon_I$. Two choices give this bound.
For $U=(\widehat D_b-\widehat D_a)/\delta$, use
$E=(a_a+a_b)/\delta+M_I\delta/2$ since the velocity differs from
its average by at most
$(M_I/\delta)\int_I|h-s|\,ds\le M_I\delta/2$ for $h\in I$.
For an initial velocity estimate $U$ with error $e_a$, use
$E=e_a+M_I\delta$ by integration. The smaller bound remains valid.

Taking the positive part preserves a Lipschitz bound, as does a
supremum over a family with the same bound. On intervals of certified
zero shortfall use rate zero. Split at velocity jumps and bound all
other intervals uniformly, including replacement plans through recovery for (12)
and every plan in the original budget through handoff for (13).

### An invariant neutral continuation

The following sufficient certificate for (7) uses one normal along
the entire neutral continuation of a state. The optimized normal in
the budget theorem can change with forecast time.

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
For $\sigma=0$, an absorbed target gives $l_0$, and straight braking
gives $l_0+\min(0,\mu V^2/(-2A))$. For a moving target with $\kappa\ne0$, put
$O=p_T+Je(\gamma)/\kappa$. Each target corner moves as
$O+R(\kappa s(h))(x(0)-O)$. Its least projection occurs at an
arc endpoint or where the radius points along $-n$. The travel distance
of the center is $V^2/(-2A)$ for braking and a full
revolution suffices otherwise. Taking the minimum over the corners
completes the construction.

**A cell spanning braking and rest.** Suppose $\sigma_n=0$ throughout
the terminal cell. Let its least current target projection be bounded
below by $L_0$ and its largest $U_E+R_f$ above by $U$. Assume moving
members have $0<V\le\bar V$, $A\le-a<0$, $|\kappa|\le\bar\kappa$,
and let $a_T$ bound the distance of a corner from the target origin.
By absorption $s(h)\le\int_0^\infty[\bar V-a\tau]_+\,d\tau
=\bar V^2/(2a)=s_{\max}$. Integrating yaw rate bounds the heading
change by $\bar\kappa s_{\max}$. The displacement of a rotating
corner $q$ is $|(R(\Delta\psi)-I_2)q|=2|q||\sin(\Delta\psi/2)|$.
Bounding the sine up to its first maximum gives the uniform test

$$
 L_0-U\ \ge\ d_*+s_{\max}
 +2a_T\sin\!\left(\tfrac12\min\{\pi,\bar\kappa s_{\max}\}\right).
$$

The two extra terms bound translation and rotation at every future
time. Already absorbed members need neither allowance. This implies
(17) for every member even with distinct stop times. Retain the
invariant membership so obtained under the common neutral command.
The admissible ego continuation and projection bound must hold over
the entire cell, including any lateral and yaw uncertainty.
This sufficient test applies only to these terminal cells. The other
continuations above remain available for nonbraking targets.
