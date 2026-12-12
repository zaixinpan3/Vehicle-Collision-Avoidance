# Output-feedback collision avoidance of two rectangles during a positive-speed encounter

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position continuously within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego prediction uses the forward-rolling domain $v_x>0$. The observer identifies target motion on positive-speed arcs.

Identify a planar vector $(x,y)$ with $x+iy$, where $i^2=-1$.
The unit complex heading $s_E=e^{i\psi_E}$ maps body coordinates to
inertial coordinates by multiplication. Its conjugate $\bar s_E$ maps
inertial coordinates back to body coordinates. For planar quantities
write $\langle n,z\rangle=\Re(\bar n z)$ for the Euclidean inner product
and $|z|=\|z\|$ for length. For $|s|=1$ this gives
$\langle n,sz\rangle=\langle\bar s n,z\rangle$.
Angles and yaw rates are real. Write $[x]_+=\max(x,0)$. Time is continuous.

Write $p=p_E$ and $\psi=\psi_E$. The ego pose in the world frame is $g_E=(p,s_E)$ in the complex representation of $SE(2)$. Its body motion is $\nu_E=(v,r)$, where $v=v_x+iv_y$ is the velocity in body axes and $r$ is the yaw rate. Under steering and longitudinal input $u=(\delta,\beta_r)$ the single-track dynamics determine $\nu_E$, and the kinematics recover the pose through
$$
 \dot\nu_E=f^\vartheta(\nu_E,u),\qquad \dot p=s_E v,\qquad \dot s_E=ir s_E,\qquad \dot\psi_E=r.
$$
Here $f^\vartheta$ is the nonlinear tire-force field with fixed physical parameters $\vartheta$. For wheel-frame forces $F_f=F_{x,f}+iF_{y,f}$ and $F_r=F_{x,r}+iF_{y,r}$, it gives $m(\dot v+irv)=e^{i\delta}F_f+F_r-F_d(v_x)$ and $I_z\dot r=l_f\Im(e^{i\delta}F_f)-l_r\Im(F_r)$. Admissible inputs respect the actuator constraints and yield unique trajectories in the physical domain. Any actuator state enters the joint state. For axle $i\in\{f,r\}$, let $\mu_i,F_{z,i},C_i>0$ be friction coefficient, normal load and cornering stiffness. The modified Fiala law with $|\beta_r|\le1$ is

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

Let $p_T,V,\gamma,A,\kappa$ denote target position, speed, course, tangential acceleration and curvature. For known rear reference distance $l_T$ and constant sideslip $|\beta|<\pi/2$, $\kappa=\sin\beta/l_T$ and body heading is $s_T=e^{i\psi_T}$ with $\psi_T=\gamma-\beta$. The moving target obeys
$$
 \dot p_T=V e^{i\gamma},\qquad \dot V=A,\qquad \dot\gamma=\kappa V,\qquad
 \dot A=\dot\kappa=0. \tag{1}
$$
At its absorbing stop the target holds the pose reached at $V=0$. The same motion law defines the observer dynamics and the target flow over the prediction horizon. Terminal membership also assumes this model and its absorbing stop over the entire infinite tail. A physical encounter guarantee lasts while that contract covers the true target, up to confirmed departure. From a moving state let $s(h)=\int_0^h[V+A\tau]_+\,d\tau$. Integrating $dp_T/ds=e^{i(\gamma+\kappa s)}$ up to this arc length gives the exact world-frame flow
$$
 p_T(h)=p_T(0)+s(h)\operatorname{sinc}(\kappa s(h)/2)\,e^{i(\gamma+\kappa s(h)/2)},\qquad
 \psi_T(h)=\gamma+\kappa s(h)-\beta ,
$$
where $\operatorname{sinc}(x)=\sin(x)/x$ by continuous extension at zero. For an initially absorbed target take $s=0$ and keep its pose. Conditional on the joint state, this flow is independent of the ego input.

### Relative motion in the measured coordinates

Put $\rho=\bar s_E (p_T-p)$ and $s_{ET}=\bar s_E s_T$. The measured target quantity is $\rho$.

Let $q=\bar s_E \dot p_T$, $s_B=\bar s_E \ddot p_T$, $d_B=q/V$, $\Omega=\kappa V$, and write $\nabla_r z=\dot z+irz$ for differentiation of a world vector expressed in rotating ego axes. Then $s_B=A d_B+iV\Omega d_B$ and $\nabla_r d_B=i\Omega d_B$. Since $\dot\Omega=\kappa A$, differentiation gives the following complex form of the nonlinear relative motion model (NRMM).
$$
 \nabla_r\rho=q-v,\qquad \nabla_r q=s_B,\qquad
 \nabla_r s_B=-\Omega^2q+3iA\Omega d_B. \tag{2}
$$
Conversely, for $V=\|q\|>0$ recover $A=\Re(\bar d_B s_B)$, $N=\Im(\bar d_B s_B)$, $\Omega=N/V$ and $\kappa=N/V^2$. Along (2), $\dot V=A$, $\dot A=\Omega N-\Omega^2 V=0$ and $\dot N=-A\Omega+3A\Omega=2A\Omega$, hence $\dot\kappa=0$. The physical body yaw is $\psi_T=\psi+\arg q-\arcsin(l_T\kappa)$ modulo $2\pi$. Substitution recovers (1), the same relative-position output and the same four body corners for every admissible ego input. These maps give a bijection of moving trajectories on $|l_T\kappa|<1$. At an absorbing stop the pose is supplied by the forward motion law.

## 2. Joint information and observer design

Each observation restricts the possible target positions at the start of
the encounter. We first describe these restrictions for each motion
hypothesis. The observer then bounds the same family of physical states.

At the current time $t$ let $z$ contain the ego and target states, persistent parameters, actuator state and any sensor bias $\eta$. The current joint physical domain imposes $V\ge0$, $|l_T\kappa|<1$ and $\beta=\arcsin(l_T\kappa)$. Relative position, ego position, yaw rate and body-frame inertial acceleration obey
$$
 \begin{aligned}
 y_\rho&=\bar s_{E,z}(p_{T,z}-p_z)+\eta_\rho+n_\rho,&
 y_p&=p_z+\eta_p+n_p,\\
 y_r&=r_z+\eta_r+n_r,&
 y_a&=\dot v_z+ir_zv_z+\eta_a+n_a .
 \end{aligned}
$$
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. The continuous observation model assumes relative position is available throughout the in-range encounter. The compensated relative position is $\rho_m=y_\rho-\hat\eta_\rho$. Its residual $e_\rho=\rho_m-\rho=(\eta_\rho-\hat\eta_\rho)+n_\rho$ has bound $\|e_\rho\|\le\epsilon_\rho$, for example the sum of the bias-compensation and noise bounds. The sensor-frame bias persists throughout the encounter. With $w_E=s_Ev$ the inertial ego velocity, define $p_m,a_m,r_m$ by subtracting the corresponding bias estimates from $y_p,y_a,y_r$. Assume $|p_m-p|\le\epsilon_p$, $|a_m-(\dot v+irv)|\le\epsilon_a$ and $|r_m-r|\le\epsilon_r$.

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
 \rho(\tau)&=\overline{s_E(\tau)}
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
the residual by $s_E$ gives the disk constraint

$$
 \big|x-\big(p_E+s_E(y_\rho-\eta_\rho)-d_\chi(\tau-a)\big)\big|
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

### Invariant displacement and body velocity

With $p=p_E$ and $\psi=\psi_E$, body acceleration is $a=\dot v+irv$. Given a body-velocity disk $\|v-v_m\|\le d_m$, use
$$
\begin{aligned}
 \dot p_f&=\alpha(p_m-p_f),& g&=p_m-p_f,&
 \nabla_{r_m}b_E&=-\alpha b_E+\hat v,\\
 \iota&=\Im(\overline{b_E}\,\overline{\hat s_E}\,g)/(\|b_E\|^2+\sigma^2),&
 \dot{\hat s}_E&=i(r_m+k_\psi\iota)\hat s_E,\\
 \nabla_{r_m}\hat v&=a_m+k_v(v_m-\hat v),&
 \dot{\hat p}&=\hat s_E\hat v+k_p(p_m-\hat p).
\end{aligned}
$$
Here $\nabla_r x=\dot x+irx$, $b_E(0)=0$ and $p_f(0)=p(0)$.
We assume exact ego initialization and positive gains. Take $|\hat s_E(0)|=1$. The heading equation preserves this modulus.
The measured rate $r_m$ drives the target observer. Under a fixed change
of world frame $p\mapsto S p+c_0$, $|S|=1$, both $g$ and $\hat s_E$
are multiplied by $S$. The body variables $b_E,\hat v$ and the heading
innovation are invariant.

Let $g_0=p-p_f^0$, where the ideal filter starts at the true position.
Then $\dot g_0=-\alpha g_0+w_E$. With $c(0)=D(0)=0$, propagate
$$
\begin{aligned}
 \dot c&=1-\alpha c, &\dot D&=-\alpha D+c a_E^+,\\
 \zeta&=g_0-cw_E, &\dot\zeta&=-\alpha\zeta-c s_E a .
\end{aligned}
$$
Since $c\ge0$ and $\|a\|\le a_E^+$ throughout the observation interval, comparison gives
$\|\zeta\|\le D$. For $t$ measured from initialization, the GNSS displacement error satisfies
$$
 E_g=(2-e^{-\alpha t})\epsilon_p,
 \qquad \|g-g_0\|\le E_g .
$$
For a speed bound $V_E^+$ and $c>0$, intersect $[0,V_E^+]$ with
$$
 \left[(\|g\|-D-E_g)/c,\ (\|g\|+D+E_g)/c\right].
$$
At $c=0$ use the speed prior. Let $I_V$ denote the resulting interval and $\mathcal V^-$ the
predicted body-velocity prior. Let $\mathcal P_t$ contain the feasible
yaw rates and vehicle parameters, including $|r-r_m|\le\epsilon_r$.
For the input $u^-$ that generated the IMU reading, set
$$
\begin{aligned}
 \mathcal V_m=\{v\in\mathcal V^-:\;&\|v\|\in I_V,\ \exists(r,\vartheta)\in\mathcal P_t,\\
 &\|a_E^\vartheta(v,r,u^-)-a_m\|\le\epsilon_a\}.
\end{aligned}
$$
Here $a_E^\vartheta=\dot v+irv$ is the resultant body force divided by
mass in the single-track dynamics. Choose $v_m$ and $d_m$ so that the disk $|v-v_m|\le d_m$ contains
$\mathcal V_m$.

With exact signals, $p_f(0)=p(0)$, and $\hat v=v$, both $g$ and
$s_E b_E$ satisfy $\dot x=-\alpha x+s_E v$ with zero initial data.
Thus $g=s_E b_E$. For $\theta=\arg(s_E\overline{\hat s_E})$ and
$q=|b_E|^2/(|b_E|^2+\sigma^2)$ the innovation becomes $q\sin\theta$.
At straight cruise $b_E=(1-e^{-\alpha t})v/\alpha$ supplies excitation
for nonzero velocity. From $\dot\theta=-k_\psi q\sin\theta$, any
initial $|\theta(0)|<\pi$ satisfies
$\tan(\theta(t)/2)=\tan(\theta(0)/2)\exp(-k_\psi\int_0^t q(s)\,ds)$.
Convergence to zero requires $\int_0^\infty q(s)\,ds=\infty$ for a nonzero
initial error. The antipodal error is also an equilibrium. At rest,
position and yaw rate alone leave heading undetermined.

For bounded errors let $e_v=\hat v-v$, $\delta r=r_m-r$ and
$e_b=s_E b_E-g_0$. Subtraction of the physical and observer equations gives
$$
\begin{aligned}
 \dot e_v &=-(k_v+ir)e_v+(a_m-a)-i\delta r\,\hat v
              +k_v(v_m-v),\\
 \dot e_b &=-\alpha e_b+s_E(e_v-i\delta r\,b_E).
\end{aligned}
$$
The term $-ir e_v$ has zero real inner product with $e_v$.
If $|e_b|\le B$, then $|g-s_E b_E|\le E_g+B=:D_g$. In particular,
$|\iota-q\sin\theta|\le |b_E|D_g/(|b_E|^2+\sigma^2)$.
The position error $e_p=\hat p-p$ satisfies
$\dot e_p=-k_p e_p+s_E e_v+(\hat s_E-s_E)\hat v+k_p(p_m-p)$.
Using $|\hat s_E-s_E|=2\sin(|\theta|/2)$ and
$\dot\theta=-\delta r-k_\psi\iota$ gives the scalar upper comparisons
$$
\begin{aligned}
\dot u_v&=-k_vu_v+\epsilon_a+\epsilon_r\|\hat v\|+k_vd_m,\\
\dot B&=-\alpha B+u_v+\epsilon_r\|b_E\|,\quad D_g=E_g+B,\\
\dot u_\psi&=-k_\psi q\sin u_\psi+\epsilon_r+
 k_\psi\|b_E\|D_g/(\|b_E\|^2+\sigma^2),\\
\dot u_p&=-k_pu_p+k_p\epsilon_p+u_v+2\|\hat v\|\sin(u_\psi/2).
\end{aligned}
$$
Initialize all four comparison radii at zero. Scalar comparison
(applied to upper right derivatives of the norms at zero) gives
$|e_v|\le u_v$, $|e_b|\le B$, $|\arg(s_E\overline{\hat s_E})|\le
u_\psi$, and $|\hat p-p|\le u_p$. Cap the angular comparison at $\pi$
when reached. When $D_g<|b_E|$, the disk $|g-s_E b_E|\le D_g$ also
bounds $\psi_E$ about $\arg g-\arg b_E$ within $\arcsin(D_g/|b_E|)$.
Define the ego enclosure $E_t$ by intersecting the physical prior with
any certified heading arc and the bounds on $(p,s,v',r')$ below.
All intersections refer to the same time.
$$
\begin{aligned}
 |p-\hat p|&\le u_p, & |v'-\hat v|&\le u_v,\\
 |s|&=1,\quad |\arg(s\overline{\hat s_E})|\le u_\psi,
 & |r'-r_m|&\le\epsilon_r .
\end{aligned}
$$

### Quadratic-phase target motion and its covariant moments

At a moving state put $d=d_B$ and $w=q=Vd$. In frozen ego axes the signed backward extension has $s=V\tau-A\tau^2/2$,
$$
 d_-=d\exp(-i\kappa s),\qquad
 h_-=\rho-d\int_0^s e^{-i\kappa x}\,dx.
$$
The integral uses a virtual extension determined by the current
state. Its signed speed may be negative before admission. To describe
the same coordinates through braking to rest, augment the target with
a signed speed clock. Use $(p_T,d_I,\nu,A,\kappa)$ in inertial axes, with $|d_I|=1$,
$\nu=V>0$ at a moving state, and
$$
 \dot p_T=[\nu]_+d_I,\quad \dot d_I=i\kappa[\nu]_+d_I,\quad
 \dot\nu=A,\quad \dot A=\dot\kappa=0 .
$$
After braking to rest ($A<0$, $\nu\le0$), $d_I$ keeps the incoming course
and $d_s=\nu/A$ is the elapsed time since stopping. In the current
frozen axes put $d=\bar s_E d_I$. The backward position $h_-$ above uses
$s_-(\tau)=-A[\tau-d_s]_+^2/2$. This follows by integrating
$[\nu-Au]_+$ from $0$ to $\tau$. The extension is constant up to $d_s$
and joins the braking arc at the stop. A target at rest throughout has $h_-=\rho$ for all
$\tau$, and retains every compatible body heading. The augmented flow has the semigroup property. Integrating the clock, speed and course over successive intervals
gives the same extended state as integrating over their union.

For $j=1,\ldots,4$, let $\lambda>0$ and put $k_j(\tau)=\lambda^j\tau^{j-1}e^{-\lambda\tau}/(j-1)!$ and $T_j=\int_0^\infty k_jh_-d\tau$, $T_0=\rho$. The polynomial travel bound ensures convergence.
If $p_T^{\rm ext}$ denotes the target trajectory extended as above, then
$h_-(t,\tau)=\bar s_E(t)(p_T^{\rm ext}(t-\tau)-p_E(t))$.
Along this extension $(\partial_t+ir)h_-=-\partial_\tau h_--v$.
Each kernel has unit mass and $k_j h_-$ vanishes at infinity.
Integration by parts gives a boundary contribution $k_j(0)\rho$,
which is $\lambda\rho$ for $j=1$ and zero otherwise. Using
$k_1'=-\lambda k_1$ and $k_j'=\lambda(k_{j-1}-k_j)$ for $j>1$
yields the moment dynamics and the measured observer below. The same
identity holds across the braking stop by continuity of the joined
position histories.
$$
 \nabla_r T_j=\lambda(T_{j-1}-T_j)-v,\qquad
 \nabla_{r_m}\hat Z_j=\lambda(\hat Z_{j-1}-\hat Z_j)-\hat v,\quad \hat Z_0=\rho_m .
$$
Only the fixed-dimensional states are propagated. The integral defines the ideal coordinates against which the observer error is measured.

### Observation and prediction in the same coordinates

Fix the axes at the current ego pose. Separate the distance traveled in
one observer time constant from the relative changes of speed and course.
For $V>0$ write

$$
 W=\frac{Vd}{\lambda},\qquad
 b=\frac{A}{\lambda V},\qquad o=\frac{\kappa V}{\lambda},\qquad
 \zeta=b+io .
$$

Thus $\nabla_r w=\lambda\zeta w$ and $W$ is expressed in the current ego axes.
With $z=\lambda\tau$, set $a(z)=1-bz$, $s(z)=z-bz^2/2$ and
$e(z)=\exp(-io s(z))$. Denote expectation under the unit-rate gamma
law of shape $j$ by $\mathbb E_j$, with $\mathbb E_0 f=f(0)$. Define

$$
\begin{aligned}
 H_j&=-\mathbb E_j\int_0^{s(z)}e^{-iox}\,dx,\\
 \sigma_h&=\int_0^{\lambda h}[1+bu]_+\,du,\\
 D_h&=\int_0^{\sigma_h}e^{iox}\,dx
 =\sigma_h\operatorname{sinc}(o\sigma_h/2)e^{io\sigma_h/2}.
\end{aligned}
$$

Substituting $V/\lambda=|W|$ in both arc lengths gives

$$
\begin{aligned}
 T_j&=\rho+H_j W,\qquad p_T^{E_t}(h)=\rho+D_hW,\\
 \psi_T^{E_t}(h)&=\arg W+o\sigma_h-\arcsin(l_T o/|W|).
\end{aligned}
\tag{2c}
$$

At a braking stop, $\sigma_h$ becomes constant. The target pose
then remains fixed while the moment coordinates evolve with the stop clock.

#### Identifiability of the moving state

Integration by parts gives
$\mathbb E_j f'=\mathbb E_j f-\mathbb E_{j-1}f$ for the functions
above. In particular, with $S_j=\mathbb E_j[ae]$,

$$
 \ell_j=T_j-T_{j-1}=-W S_j .
$$

Taking the ratio of adjacent increments removes translation and complex scale.

**Lemma (Three ideal moments).** For $V>0$ and $|b|,|o|\le B=1/30$, the three ideal moments
$(T_1,T_2,T_3)$ determine the moving state uniquely within this domain.

**Proof.** Differentiation of $ae$ gives
$S_{j-1}-S_j=\mathbb E_j[(b+io a^2)e]$. Subtracting
$\zeta S_j$ leaves $b\mathbb E_j[z(b-io a)e]$. Hence

$$
 R_j=\frac{\ell_{j-1}}{\ell_j}-1
 =\zeta+b\frac{K_j}{S_j},\qquad
 K_j=\mathbb E_j[z(b-io a)e].
$$

We bound the perturbation of the identity in real Euclidean coordinates
$(b,o)$. Polynomial domination permits differentiation under the integral.
With $f=b-io a$,

$$
\begin{aligned}
 |e-1|&\le B(z+Bz^2/2),& \|De\|&\le z+Bz^2,\\
 |f|&\le B(3/2+Bz),&\|Df\|&\le1+2Bz .
\end{aligned}
$$

For $j\le3$, use $\mathbb E_j z^k\le (k+2)!/2$ for $1\le k\le4$. The product rule gives

$$
\begin{aligned}
 |S_j-1|&\le B(6+6B)<0.21,\\
 |K_j|&\le B(9/2+12B)<1/6,\\
 \|DS_j\|&\le6+24B+60B^2<7,\\
 \|DK_j\|&\le3+24B+B(18+150B+360B^2)<5 .
\end{aligned}
$$

Thus $S_j\ne0$ and

$$
 \|D(bK_j/S_j)\|
 \le\frac{1/6+5B}{0.79}+\frac{7B}{6(0.79)^2}<\tfrac12 .
$$

Integrating along any segment in the square yields
$|R_j(\zeta)-R_j(\zeta')|\ge|\zeta-\zeta'|/2$.
Thus $R_3$ determines $\zeta$.
Then $W=-\ell_j/S_j$, $\rho=T_1-H_1 W$,
$V=\lambda|W|$, $d=W/|W|$, $A=\lambda b V$ and
$\kappa=\lambda o/V$. $\square$

#### Algebraic identity of the four moments

The fourth moment supplies a cubic equation for $b$. Put $X_j=T_j-T_1$ and
$W_1=W+io(T_1-\rho)$. In scaled time the backward chord obeys
$\partial_z h_-=-a[W+io(h_--\rho)]$. Applying the same integration by parts
and $\mathbb E_j[zf]=j\mathbb E_{j+1}f$ yields

$$
 \ell_j=(jb-1)W_1+io(jbX_{j+1}-X_j).
$$

For fixed real $(b,o)$, set $Y_j=\ell_j-io(jbX_{j+1}-X_j)$.
Since $2(3b-1)-3(2b-1)=1$, the inverse is polynomial,

$$
\begin{aligned}
 W_1&=2Y_3-3Y_2,\qquad \ell_1=(b-1)W_1+iobX_2,\\
 \rho&=T_1-\ell_1,\qquad W=W_1-io\ell_1 .
\end{aligned}
$$

It uses only $T_1,\ldots,T_4$ and works even at $b=1/3$ and
$b=1/2$. Thus the map from $(\rho,W)$ to four moments has rank two
for every finite pair. Identifying the pair itself is a separate
question. Eliminating $W_1$ between rows two and three gives

$$
\begin{aligned}
 N(x)&=(1-3x)\ell_2-(1-2x)\ell_3,\\
 K(x)&=(1-3x)\ell_3-3x(1-2x)\ell_4,\\
 N(b)&=ioK(b),\qquad \Re(N(b)\overline{K(b)})=0 .
\end{aligned}
\tag{2d}
$$

For ideal data in the three-moment lemma, this cubic has exactly one
root in $[-B,B]$. Indeed, write $r_- = R_3$ and
$r_+=\ell_4/\ell_3-1$. The preceding estimates give $|r_-|<0.056$.
The identity for $S_3-S_4$ gives
$|r_+|\le B(2+8B+20B^2)/0.79<0.1$. Thus

$$
\begin{aligned}
 n(x)&=N(x)/\ell_3=-x+(1-3x)r_-,\\
 k(x)&=K(x)/\ell_3=k_0(x)-3x(1-2x)r_+,\\
 k_0(x)&=1-6x+6x^2\ge0.8 .
\end{aligned}
$$

Here $|k-k_0|<0.011$ and $|k'|<6.75$. For $x\ne b$, the divided
difference $q=(n(x)-io k(x))/(x-b)$ satisfies
$|q+1|\le3|r_-|+6.75B<0.525$. Consequently

$$
 -\Re(q\bar k)\ge0.475(0.8)-1.525(0.011)>1/3 .
$$

Since $\Re(n\bar k)=(x-b)\Re(q\bar k)$, the root is unique.
Here $K(b)\ne0$, so $o=\Im(N(b)/K(b))$ and the polynomial inverse
recovers $(\rho,W)$. With uncertain moments we retain the undivided
identity, including its degenerate cases.

### Recursive joint error certificate

Let $\mathbf T=(T_1,\ldots,T_4)^\top$, $e=\hat Z-\mathbf T$, $A_J=\lambda(N-I)$ with ones on the first subdiagonal of $N$, $b_J=\lambda e_1$, $\delta v=\hat v-v$, $\delta r=r_m-r$. Then
$$
 \dot e=(A_J-irI)e+b_J e_\rho-\mathbf1\delta v-i\delta r\hat Z .
$$
Up to a common unit phase the transition over $h$ is
$e^{-\lambda h}\sum_{k=0}^3(\lambda h N)^k/k!$.
Its row $j$ has absolute sum $M_j(h)$ and radar impulse magnitude
$-M_j'(h)$, where

$$
 M_j(h)=e^{-\lambda h}\sum_{k=0}^{j-1}(\lambda h)^k/k! .
$$

Let $\|e\|_\infty=\max_j|e_j|$, $d_v=u_v+\epsilon_r\|\hat Z\|_\infty$
and $\Delta=t-a$. Variation of constants gives

$$
\begin{aligned}
 |e_j(t)|\le{}& M_j(\Delta)\|e(a)\|_\infty
       +(1-M_j(\Delta))\epsilon_\rho\\
 &+\int_a^t M_j(t-s)d_v(s)\,ds .
\end{aligned}
$$

Thus the radar gain is one in every channel, attained by a constant
error in fixed axes at steady state. Since $\int_0^\infty M_j=j/\lambda$,
the maximum error is bounded by
$M_4(\Delta)\|e(a)\|_\infty+\epsilon_\rho+(4/\lambda)\sup_{[a,t]}d_v$.
This proves input-to-state stability (ISS). Integrability of both
kernels gives convergence to zero when the actual forcing tends to
zero. Unique physical reconstruction still requires identifiability.

For $\mu_\rho,\mu_v,\mu_r>0$ with sum $\mu<2\lambda$, consider the Hermitian shape $P=P^*\succeq0$ and $e\in P^{1/2}\mathbb B_{\mathbb C^4}$, where $\mathbb B$ denotes a closed unit ball. Set
$$
\begin{aligned}
 \dot P={}&A_JP+PA_J^*+\mu P+\epsilon_\rho^2 b_Jb_J^*/\mu_\rho\\
 &+u_v^2\mathbf1\mathbf1^*/\mu_v+\epsilon_r^2\hat Z\hat Z^*/\mu_r .
\end{aligned}
$$
Write each forcing as $f_k=v_k u_k$ with $|u_k|\le d_k$ so that
its shape term is $d_k^2v_kv_k^*/\mu_k$. Ellipsoid membership is
equivalent to $X=P-ee^*\succeq0$, including for singular $P$,
by factoring through $P^{1/2}$ on its range. The common phase cancels
from $\dot X$. Completing squares with $w_k=e-f_k/\mu_k$ gives

$$
\begin{aligned}
 &\dot X-A_JX-XA_J^*-\mu X\\
 &\quad=\sum_k\left(\mu_k w_kw_k^*
       +\frac{d_k^2-|u_k|^2}{\mu_k}v_kv_k^*\right)\succeq0 .
\end{aligned}
$$

The flow of $A_J+\mu I/2$ transports $X(a)$ and this positive
forcing by congruence, preserving $X\succeq0$.

At admission time $a$ initialize $\hat Z_j=\rho_m$ for every $j$. Let $V_0^+$
and $A_0^+$ bound target speed and absolute tangential acceleration
at admission. The backward travel magnitude is bounded by
$V_0^+\tau+A_0^+\tau^2/2$, including a braking history joined to rest.
The first two moments of the gamma law bound the travel part of row $j$ by
$r_j=V_0^+j/\lambda+A_0^+j(j+1)/(2\lambda^2)$. The common radar
error and the four travel disks are enclosed by the initial shape

$$
 P(a)=2\big(\epsilon_\rho^2\mathbf1\mathbf1^*+
                        4\operatorname{diag}(r_1^2,\ldots,r_4^2)\big).
$$

Indeed, the squared support of the sum is bounded by twice the sum
of the squared supports, and Cauchy–Schwarz bounds the sum of the
four travel supports.

## 3. From moment uncertainty to joint prediction

For fixed $(b,o)$, stack
the rows $(1,H_j)$ into $H$ and put $L_h=(1,D_h)$.
Equation (2c) becomes

$$
 \mathbf T=H\theta,\quad p_T^{E_t}(h)=L_h\theta,\qquad
 \theta=(\rho,W)^\top .
$$

Thus the same two complex coordinates generate both the measured
moments and the entire future center trajectory. Define

$$
 \mathcal E_t(b,o)=\{\theta:\hat Z-H\theta\in
                          P^{1/2}\mathbb B_{\mathbb C^4}\}.
\tag{3}
$$

A necessary condition follows immediately from (2d).
Let the row $l$ act by $l\mathbf T=N(b)-ioK(b)$. Since $l\mathbf T=0$,

$$
 |l\hat Z|^2\le lPl^* .
$$

This quadratic inequality in $o$ follows from $lH=0$ and
Cauchy–Schwarz. The joint restriction is (3).

**Lemma (Conditional prediction).** For $P\succ0$ the polynomial left inverse ensures $H^*P^{-1}H\succ0$. Put

$$
\begin{aligned}
 M&=H^*P^{-1}H,\qquad \theta_0=M^{-1}H^*P^{-1}\hat Z,\\
 r_0^2&=\|\hat Z-H\theta_0\|_{P^{-1}}^2 .
\end{aligned}
$$

The set in (3) is empty for $r_0^2>1$.
Otherwise its exact image under $L_h$ is the disk

$$
\begin{aligned}
 L_h\mathcal E_t(b,o)&=m_h+R_h\mathbb B_2,\qquad m_h=L_h\theta_0,\\
 R_h^2&=(1-r_0^2)L_hM^{-1}L_h^* .
\end{aligned}
\tag{3a}
$$

**Proof.** With $\|x\|_A^2=x^*Ax$, the normal equations give

$$
 \|\hat Z-H\theta\|_{P^{-1}}^2
 =r_0^2+\|\theta-\theta_0\|_M^2 .
$$

Mapping this ball by $L_hM^{-1/2}$ gives the stated radius.
Equality is attained along $M^{-1}L_h^*$ with arbitrary complex phase. $\square$

Writing $\Sigma=(1-r_0^2)M^{-1}$ exhibits the contribution of
position–velocity correlation,

$$
 R_h^2=\Sigma_{11}+2\Re(\overline{D_h}\Sigma_{12})+|D_h|^2\Sigma_{22}.
$$

Physical restrictions can shrink the disk. For singular $P$, (3) requires the residual to lie in
$\operatorname{range}P$ with squared $P^\dagger$-norm at most one.
Restrict (3)
to the physical prior before projection. The identifiability domain limits only the uniqueness claim.

### Observer constraints and forecast inclusion

Translation by $x$ adds $\bar s_E(t)x$ to the entire backward position
history in the current ego axes. The moment kernels have unit mass, so
for every $\chi$, including a stopped target,

$$
 \mathbf T(z_t(\chi,x))
    =\mathbf b_t(\chi)+\mathbf1\,\bar s_E(t)x .
$$

Here $\mathbf b_t$ is the moment vector evaluated at $x=0$. For fixed
observations the residual $\hat Z-\mathbf T(z_t(\chi,x))$ is affine
in $x$. Requiring it to lie in the error ellipsoid gives a closed
convex position constraint even for singular $P$.

Every trajectory compatible with the same prior, inputs and measurements
satisfies the observer error equations with the same forcing bounds,
provided the initialization and bounds are uniform on that family.
Applying the comparisons to each such trajectory yields

$$
 \Theta_t\subseteq
 \{z:\ z_E\in E_t,\quad\hat Z-\mathbf T(z)
                \in P^{1/2}\mathbb B_{\mathbb C^4}\}.
$$

These constraints leave the exact posterior unchanged. They can reduce
an outer approximation of it.

Write $\Phi_h^u$ for the joint flow, $\mathcal X_t(h;u)=\Phi_h^u(\Theta_t)$
for its forecast and $(\mathsf S_\delta u)(h)=u(h+\delta)$ for the
remaining input. After a common applied prefix of duration $\delta$,
every surviving pair satisfies
$z_{t+\delta}(\chi,x)=\Phi_\delta^u(z_t(\chi,x))$. By (2b), each such
pair was possible at time $t$. Applying the remaining input to its
current image is equivalent to applying $u$ for $\delta+h$ from its
previous image. Hence

$$
\begin{aligned}
 z_{\rm true}(t+\delta)&\in\Theta_{t+\delta}\subseteq\mathcal X_t(\delta;u),\\
 \mathcal X_{t+\delta}(h;\mathsf S_\delta u)&\subseteq\mathcal X_t(h+\delta;u).
\end{aligned}
\tag{4}
$$

For an outer information state $\widehat\Theta$, the same argument
needs only

$$
 z_{\rm true}(t+\delta)\in\widehat\Theta_{t+\delta}
 \subseteq\Phi_\delta^u(\widehat\Theta_t).
$$

For example, intersect the propagated prior with the new sensor and
observer constraints. Flow composition then gives the same forecast
inclusion. Independently recomputed enclosures can contain the truth
and still violate this inclusion. Below $\Theta$ may denote either
update, provided every projection covers the same joint family,
including compatible stopped targets.

## 4. Robust clearance and terminal continuation

### Robust rectangle clearance

Let $B_E,B_T$ be the congruent closed body rectangles centered at the
vehicle reference points. Write $\langle n,x\rangle=\Re(\bar n x)$,
$h_B(n)=\max_{x\in B}\langle n,x\rangle$ and $s_{ET}=\bar s_E s_T$.
The rectangles meet exactly when $\rho$ belongs to
$Z=B_E\oplus(-s_{ET}B_T)$. The signed clearance is

$$
 g(z)=\max_{|n|=1}
 \{\langle n,\rho\rangle-h_{B_E}(n)-h_{B_T}(-\bar s_{ET}n)\}.
\tag{5}
$$

Indeed, the last two supports sum to $h_Z(n)$. Outside $Z$ the
projection of $\rho$ onto $Z$ supplies a maximizing unit normal.
Inside, the largest disk centered at $\rho$ contained in $Z$ has radius
$\min_{|n|=1}(h_Z(n)-\langle n,\rho\rangle)$. Thus $g$ is positive
outside, zero at contact and negative in overlap.

**Lemma (Two segments for congruent rectangles).** Reduce the relative heading modulo $\pi$ to
$\delta\in[-\pi/2,\pi/2]$. In the axes of the heading bisector put
$x=(|\Re w|,|\Im w|)$, $w=e^{-i\delta/2}\rho$,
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

For a common input $u$, define the worst compatible clearance

$$
 G_t(h;u)=\inf_{z\in\Theta_t}g(\Phi_h^u(z)).
\tag{6}
$$

The two-segment formula evaluates the full distance dual for one pose.
Taking only the two face projections can underestimate exterior distance
near a corner.

#### Signed clearance over the observation history

Fix $\chi$, the common input $u$ and the forecast time $\tau=t+h$.
By (2a), contact or overlap occurs when some $e\in B_E$ and $c\in B_T$
satisfy $p_E+s_E e=x+d_\chi(\tau-a)+s_T c$. Thus the collision polygon
in the coordinates of the target position at admission is

$$
 Z_\chi=p_E-d_\chi(\tau-a)+\big(s_E B_E\oplus(-s_T B_T)\big),
$$

with all poses evaluated at $\tau$. Translating and rotating (5) gives
the signed clearance as a function of $x$. For information states
represented by the position sets in (2b), (6) becomes

$$
\begin{aligned}
 g_\chi(x)&=\max_{|n|=1}\{\langle n,x\rangle-h_{Z_\chi}(n)\},\\
 G_t(h;u)&=\inf_{\chi:X_t(\chi)\ne\varnothing}
              \ \inf_{x\in X_t(\chi)}g_\chi(x).
\end{aligned}
\tag{6a}
$$

The maximizing normal may depend on both $\chi$ and $x$. The same
input must work for all of them. Convexity in $x$ alone gives no
convexity guarantee for the coupled control problem.

**Proposition (Conditional signed clearance).** Fix $\chi,h,u$.
If $\mathcal C_i=\mathcal C_i(\chi)$ are closed convex sets with
nonempty intersection $X_t(\chi)$, then

$$
 \min_{x\in X_t(\chi)}g_\chi(x)=
 \sup_{i,j\in\mathcal I_t}\ \min_{x\in\mathcal C_i\cap\mathcal C_j}g_\chi(x).
\tag{6b}
$$

Repeated indices are allowed. For a finite family the supremum is a maximum.

**Proof.** The maximum in (6a) is over affine functions with unit
gradients. Thus $g_\chi$ is convex and $1$-Lipschitz even in overlap.
The bound $g_\chi(x)\ge |x|-\max_{z\in Z_\chi}|z|$ makes every sublevel
set compact. All the displayed minima exist. Each pairwise intersection
contains $X_t(\chi)$, so the right side cannot exceed the left side.

We use [Helly's theorem in the plane](https://homepages.math.uic.edu/~suk/helly.pdf)
(Matoušek, Theorem 1.3.2). Any finite family of convex sets with empty
intersection has a subfamily of at most three with empty intersection.
To see this, take a minimal such subfamily and for each member choose
a point common to all the other members. If there are at least four
members, four chosen points are affinely dependent in the plane.
Splitting the dependence into positive and negative coefficients and
normalizing each side gives the same point as convex combinations of
two disjoint groups. For every member at least one combination uses
only points in that member. The common point then lies in every
member, a contradiction.

For $b$ strictly below the left side of (6b), put
$K_b=\{x:g_\chi(x)\le b\}$. If $K_b$ is empty, every pair has minimum
above $b$. Otherwise the open complements of the $\mathcal C_i$ cover
$K_b$. Compactness gives a finite subcover even for a continuous
observation history. Apply the planar result to the corresponding
constraints together with $K_b$. A subfamily of at most three with
empty intersection must contain $K_b$, since all constraints share a
point. The remaining one or two constraints give a minimum above $b$.
Taking $b$ up to the left side proves (6b). $\square$

For example, in meters let $Z_\chi=[-4,0]\times[-1,1]$ and take two
disks of radius $0.5$ centered at $(0.5,\pm0.3)$. Each alone admits
contact. Averaging the squared inequalities gives
$(x_1-0.5)^2+x_2^2\le0.16$, so $x_1\ge0.1$. Both disks contain
$(0.1,0)$, which attains the joint minimum clearance of $0.1$.

The pair may vary with $\chi,h,u$ and may only approach the supremum
for an infinite family. For example, with the same polygon the sets
$[1-1/k,2]\times[-1,1]$, $k=1,2,\ldots$, give a joint minimum of
$1$ while every pair gives less. Consistency requires a separate check.
Three unit disks with centers at the vertices of an equilateral
triangle of side $1.8$ intersect pairwise, yet their common
intersection is empty since the circumradius is $1.8/\sqrt{3}>1$.
Thus (6b) applies inside the infimum over surviving hypotheses in (6a).
The history must still constrain future updates.

#### From moment errors to vertex errors

To bound (6) for a family of motions, group moving hypotheses by
$(b,o)$ and speed and bound the projections of all compatible corners.
These bounds also apply when some position constraints are nonconvex.
Express each trajectory in
axes fixed at its own initial ego pose. All ego trajectories start at
the origin with zero heading and each target starts at its own $\rho$.
Common initial position and yaw errors cancel from clearance.

For fixed $(b,o)$ and $P\succ0$, write $\theta_0=(\rho_0,W_0)^\top$,
$m=M_{11}$, $k=M_{12}/m$, $\nu=M_{22}-m|k|^2>0$ and
$\Delta=1-r_0^2$. Completing the square a second time gives
$$
 m|u_\rho|^2+\nu|W-W_0|^2\le\Delta,\qquad
 u_\rho=\rho-\rho_0+k(W-W_0).
$$
Fix a moving speed with $r_W=V/\lambda>|l_T o|$. Then
$\beta=\arcsin(l_T o/r_W)$ on the physical branch. With initial
relative body heading $s=s_{ET}$ and $a=r_W e^{i\beta}$, we have
$W=as$. Each target corner $c_\ell$ follows
$$
\begin{aligned}
 p_{T,\ell}(h)&=\rho_0+kW_0+u_\rho+C_\ell(h)s,\\
 C_\ell(h)&=(D_h-k)a+c_\ell e^{io\sigma_h}.
\end{aligned}
$$
This expression freezes at a predicted stop and never divides a
corner offset by speed.

**Lemma (Corner projections at fixed speed).**
Before additional physical restrictions, the convex hull of the
joint $(u_\rho,s)$ slice is
$$
\begin{aligned}
 |s|&\le1,\qquad |u_\rho|^2\le \alpha+2\Re(\chi_c s),\\
 \alpha&=\frac{\Delta-\nu(r_W^2+|W_0|^2)}{m},
 \qquad \chi_c=\frac{\nu\overline{W_0}a}{m}.
\end{aligned}
\tag{6c}
$$
Thus it gives the exact support of every affine corner projection.

**Proof.**
Expand $|as-W_0|^2$ using $|s|=1$ before relaxing the circle.
The displayed set is convex. At fixed $u_\rho$ any interior heading
in the unit disk lies on a chord of constant $\Re(\chi_c s)$. Both endpoints
are feasible unit headings. If $\chi_c=0$ any chord through the point
works. This proves the reverse inclusion.
$\square$

For unit $n$, the support of corner $c_\ell$ is
$\langle n,\rho_0+kW_0\rangle$ plus
$$
 \inf_{\lambda_c>0}\left\{\lambda_c \alpha+\frac{1}{4\lambda_c}
                  +|\bar n C_\ell(h)+2\lambda_c\chi_c|\right\}.
$$
Indeed, dualize the quadratic constraint in (6c)
with multiplier $\lambda_c$. Maximizing over $u_\rho$ gives
$1/(4\lambda_c)$ and maximizing over the unit disk gives the modulus.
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

#### A continuous interval

Let $\mathcal B_E(h),\mathcal B_T(h)$ denote occupied rectangles.
On $I=[a,b]$ let $Z_m=\widehat{\mathcal B}_T(m)\oplus
(-\widehat{\mathcal B}_E(m))$ at either endpoint $m$. Each relative
vertex difference $D_{j\ell}$ has endpoint error at most
$a_m=\max_j a_j^E(m)+\max_\ell a_\ell^T(m)$. Suppose the relative
vertex velocities are absolutely continuous with
$|\ddot D_{j\ell}|\le M_I$ almost everywhere, uniformly over $\Theta_t$.
One may sum the rigid-body bounds
$|\ddot p|+|c|(|\dot r|+r^2)$ for the corresponding corners.
An interval crossing a velocity jump requires separate bounds on
each smooth piece. Define

$$
 P_I=\operatorname{conv}(Z_a\cup Z_b),\qquad
 \varepsilon_I=\max(a_a,a_b)+M_I(b-a)^2/8 .
$$

Every projection of the deviation from the endpoint chord is bounded
by $M_I(h-a)(b-h)/2$ by the scalar interpolation remainder.
Taking the supremum over unit directions gives the same norm bound.
The nominal chord lies in $P_I$ and the endpoint errors interpolate
convexly. Taking the convex hull over vertex pairs therefore gives

$$
 \mathcal B_T(h)\oplus(-\mathcal B_E(h))
       \subseteq P_I\oplus\varepsilon_I\mathbb B_2 .
$$

Applying the distance dual to this inclusion yields, throughout $I$,

$$
 G_t(h;u)\ge
 \underbrace{\max_{|n|=1}\min_{x\in P_I}\langle n,x\rangle}_{s(P_I)}
 -\varepsilon_I .
\tag{6d}
$$

A direction-dependent bound follows from the same interpolation.
For each $n$, replace the two nominal endpoint minima minus
$\max(a_a,a_b)$ by the smaller of the two certified endpoint gaps
along $n$. Each gap is the lower target projection minus the upper
ego projection. Subtract $M_I(b-a)^2/8$ before maximizing over $n$.
Each endpoint polygon has at most eight vertices, so $P_I$ has at most
sixteen. Convexification can fill space between distinct safe motions.
Consequently failure of this lower bound to certify separation leaves
the physical clearance undecided.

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
state. The construction below uses the stated rolling dynamics.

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
                  \langle n,e^{i\phi}\rangle\right]_+,\\
 K&=\sqrt{1+a_E^2/d_c^2},\qquad R(z)=Ky/\lambda_f .
\end{aligned}
$$

Both factors of $\sigma_n$ are nonnegative and nonincreasing.
For each ego point $p_e=p_E+s_E e$, the projection of
$s_E v_x$ is at most $\sigma_n$. The remaining speed is bounded by
$|v_y|+a_E|r|\le Ky$. Hence

$$
 \langle n,\dot p_e\rangle\le\sigma_n+Ky,\qquad \dot R\le-Ky .
\tag{7a}
$$

Write $U_E(z,n)$ for the maximum current ego projection. Define
the least future target projection in a frame moving at speed $\sigma$
along $n$ by

$$
 L_T^\sigma(z,n)=\inf_{s\ge0}
 \min_{p\in\mathcal B_T(s)}\{\langle n,p\rangle-\sigma s\}.
$$

The separation surplus is

$$
 F(z,n)=L_T^{\sigma_n(z)}(z,n)-U_E(z,n)-R(z)-d_* .
\tag{7b}
$$

**Lemma (Fixed normal).** On the invariant rolling domain with admissible neutral continuation,
$F(z,n)\ge0$ for some unit $n$ defines a positively invariant
subset of $K_f$.

**Proof.** Put $z_h=\Phi_h^0(z)$, $\sigma=\sigma_n(z)$ and
$\sigma'=\sigma_n(z_h)\le\sigma$. Integrating the pointwise
bound and restricting the target infimum to times after $h$ give

$$
\begin{aligned}
 U_E(z_h,n)&\le U_E(z,n)+\sigma h+R(z)-R(z_h),\\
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

Let $\mu=\langle n,e^{i\gamma}\rangle$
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
$O=p_T+i e^{i\gamma}/\kappa$. Each target corner moves as
$O+e^{i\kappa s(h)}(x(0)-O)$. Its least projection occurs at an
arc endpoint or where the radius points along $-n$. The travel distance
of the center is $V^2/(-2A)$ for braking and a full
revolution suffices otherwise. Taking the minimum over the corners
completes the construction.

## 5. The primary value as a control barrier function

Fix $T>0$. Write $\mathcal U_t(T)$ for the common admissible inputs on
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
[Huang et al.](https://arxiv.org/abs/2502.08400), minimize the
accumulated shortfall in design clearance,

$$
\begin{aligned}
 c_t(h;u)&=[d_*-G_t(h;u)]_+,\qquad D_t(u)=\int_0^\infty c_t(h;u)\,dh,\\
 \mathcal V(\Theta_t,T)&=\inf_{u\in\mathcal U_t(T)}D_t(u).
\end{aligned}
\tag{8}
$$

The integrand vanishes from handoff onward. The empty infimum is $+\infty$.
Let $\bar u_t$ be the nominal control Lyapunov function (CLF) command
forecast for the prescribed path and cruise speed. Define

$$
 J_{\rm nom}(u)=\int_0^T\|u(h)-\bar u_t(h)\|_{W_u}^2\,dh,\qquad W_u\succ0 .
$$

Associate each admissible plan with its handoff time $H$.
The PCBF–CLF problem orders the two objectives lexicographically,

$$
\begin{aligned}
 \underset{u,\,\xi}{\operatorname{lex\,min}}\quad&
 \left(\int_0^\infty \xi(h)\,dh,\ J_{\rm nom}(u)\right)\\
 \text{subject to}\quad&
 u\in\mathcal U_t(T),\quad \xi(h)\ge0,\\
 & G_t(h;u)+\xi(h)\ge d_*,\quad h\ge0,\\
 & \xi(h)=0\quad (h\ge H).
\end{aligned}
\tag{8a}
$$

For fixed $u$ the pointwise least slack is $c_t$. Eliminating it
recovers (8) as the primary value. The nominal
criterion breaks ties among primary minimizers.

At each decision time $t$ the trajectory-wise barrier condition asks
for a common input such that, along every compatible observation
trajectory, the value at each prefix endpoint plus the accumulated
predicted deficit is at most its value at $t$. The zero level must
imply the design clearance and be controlled invariant.

**Main theorem (Value function barrier).** Under (4), continuous footprint motion,
admissibility under restriction, invariant continuation
(7) and attainment of (8),
$\mathcal V(\cdot,T)$ is a trajectory-wise output-feedback control
barrier function on its feasible domain.

**Proof.** Execute a prefix of duration $\delta$ of any feasible $u$.
The shift $\mathsf S_\delta u$ is zero from $[H-\delta]_+$ onward.
By (4) and terminal invariance it is feasible
for any new horizon $T'\ge[H-\delta]_+$. At physical time $t+\delta+h$
each surviving hypothesis has the same collision polygon under the
remaining input. By (2b) the infima in (6a) now range over a subset
of the original pairs $(\chi,x)$. More generally, applying (4) to
(6) gives

$$
 G_{t+\delta}(h;\mathsf S_\delta u)\ge G_t(h+\delta;u).
$$

This step holds without the convexity assumption of (6b). Thus
$c_{t+\delta}(h;\mathsf S_\delta u)\le c_t(h+\delta;u)$.
Integrating proves the single shift inequality

$$
 D_{t+\delta}(\mathsf S_\delta u)+\int_0^\delta c_t(h;u)\,dh\le D_t(u).
\tag{9}
$$

This proves recursive feasibility. For a primary minimizer $u^\star$
and any such $T'$ it gives

$$
 \mathcal V(\Theta_{t+\delta},T')+\int_0^\delta c_t(h;u^\star)\,dh
 \le\mathcal V(\Theta_t,T).
$$

Each individual deficit is continuous, so their supremum $c_t$ is
lower semicontinuous. Set $T'=T$, divide by $\delta$ and take the
upper limit as $\delta\downarrow0$. The upper right derivative at
the decision time satisfies $D^+\mathcal V\le-c_t(0;u^\star)$.
This comparison restarts at each primary optimum. After an observation, the previous suffix can be suboptimal,
so the comparison need not hold between arbitrary intermediate times
without reoptimization. A strict shortfall on any compatible
trajectory would persist on an interval of positive length. Hence
value zero ensures $g\ge d_*$, and nonnegativity and descent
preserve that level. $\square$

### One budget for feasible plans

For a feasible control reaching $K_f$, let $\xi_t(h)$ be
an integrable upper bound on $c_t(h;u)$, zero from handoff onward.
For a partition of $[0,H)$ into intervals $I$, (6d) gives
$\xi_t(h)=[d_*+\varepsilon_I-s(P_I)]_+$ on each $I$, using its closure for the endpoint bound.
Therefore

$$
 \mathcal V(\Theta_t,T)\le D_t(u)\le B_t,\qquad
 B_t=\int_0^\infty\xi_t(h)\,dh .
$$

By the pointwise inequality in the proof of the value function theorem,
$(\mathsf S_\delta u,\mathsf S_\delta\xi_t)$ remains feasible
after the applied prefix. The same bound holds on every remaining subinterval.
Replacement plans must satisfy the same physical and terminal conditions
and the cap

$$
 B_{t+\delta}\le B_t-\int_0^\delta\xi_t(h)\,dh .
\tag{10}
$$

The restricted pair meets this cap with equality. Hence it preserves
every primary minimizer paired with its exact density $c_{t+\delta}$.
A more restrictive family of upper bounds must admit the shifted
density for this feasibility argument and the exact minimizing density
for the same optimality conclusion.
For an arbitrary feasible pair, the cap controls the accepted budget.
The optimal-value inequality uses a primary minimizer.

**Corollary (Cumulative shortfall).** Assume the containment, continuity and shift conditions of
the value function theorem, a feasible certificate at admission $a$,
and locally finite plan changes satisfying (10)
at the change times. Let $C(t)=\int_a^t[d_*-g(z(s))]_+\,ds$
and let $B_{\rm rem}(t)$ be the unspent integral of the active density.
Then every feasible sequence of such plans satisfies

$$
 C(t)+\mathcal V(\Theta_t,T)\le C(t)+B_{\rm rem}(t)\le B_a .
\tag{11}
$$

**Proof.** At any time the remaining plan is feasible for horizon $T$.
Between changes, $\dot C\le\xi$ and $\dot B_{\rm rem}=-\xi$
almost everywhere at the elapsed plan time. At a switch $C$ is
continuous and (10) bounds the jump in
$B_{\rm rem}$ by zero. Integrating proves (11). $\square$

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
                \le\mathcal W(a),\\
 \inf_{z\in\mathcal A_t}g(z)&\ge d_*-\sqrt{L_g B_a+q(a)^2/2}.
\end{aligned}
\tag{12}
$$

Thus $\mathcal W(a)<d_*^2$ precludes contact even when the initial
gap is below the design clearance.

**Proof.**
The remaining density $\xi_t$ bounds $f_t$ in both cases.
Since $|(f_t^2)'|\le2L_g f_t$ almost everywhere on either
interval, integration gives

$$
 |f_t(h)^2-q(t)^2|\le 2L_g\int_0^h\xi_t(s)\,ds .
$$

At the end of an executed prefix, $q(t+\delta)\le f_t(\delta)$
by (4). The upper bound with $h=\delta$ and
(10) give $\mathcal W(t+\delta)\le\mathcal W(t)$.
Terminal continuation ensures a first zero of $f_t$. At that zero
the same inequality gives $q(t)^2\le2L_g B_{\rm rem}(t)$.
Together these prove (12) without differentiating the
information set. $\square$

For primary minimizers, (9) gives the same result
with $\mathcal V$ in place of $B_{\rm rem}$ at decision times.

### Clearance rate in relative coordinates

The peak bound in (12) is sharp given only the
budget, initial shortfall and rate. A rise from $q(a)$ to $Q\ge q(a)$
at rate $L_g$ followed by a return to zero at rate $-L_g$ uses
exactly $(Q^2-q(a)^2/2)/L_g$ of the budget.

In fixed inertial axes put
$D_{j\ell}=p_T+s_T c_\ell-p_E-s_E e_j$.
Then $g=\max_{|n|=1}\min_{j,\ell}\langle n,D_{j\ell}\rangle$.
Each unit projection is $1$-Lipschitz in the largest vertex
displacement. Extrema preserve this bound and a common rotation
preserves $g$. Thus

$$
 |g(D')-g(D)|\le\min_{|s|=1}\max_{j,\ell}|D'_{j\ell}-sD_{j\ell}|.
$$

Set $D'=D(t+h)$, $D=D(t)$ and $s=e^{i\omega h}$. Divide by
$|h|$ and pass to the limit for each real $\omega$. Along absolutely
continuous vertex paths this gives, almost everywhere,
$$
\begin{aligned}
 |\dot g|&\le\inf_{\omega\in\mathbb R}\max_{j,\ell}
      |\dot D_{j\ell}-i\omega D_{j\ell}|\\
 &\le |\dot p_T-\dot p_E|+a_E|r|+a_T|\Omega|.
\end{aligned}
$$
The second bound uses $\omega=0$, with $a_E,a_T$ the
maximum corner radii and $\dot p_T=\Omega=0$ at an absorbing stop.
Any trial rotation gives an upper bound. A common rigid rotation
contributes zero at its own angular rate.

For an interval of length $\delta$ with the acceleration bound
$M_I$ in (6d), let $\widehat D_m$ denote
the nominal vertex differences at $m=a,b$. For each pair let $U$ be a
constant velocity with $|\dot D-U|\le E$ throughout the interval.
A sufficient rate for each fixed $\omega$ is
$$
 L_I(\omega)=\max_{j,\ell,\,m\in\{a,b\}}|U-i\omega\widehat D_m|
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
other intervals uniformly, including replacement plans through recovery.

Zero initial budget preserves $d_*$ by continuity without a rate
assumption. A positive budget alone permits contact. The guarantee
covers the encounter while the model and sensing assumptions hold.
Confirmed departure ends the encounter. A later encounter requires
fresh admission.
