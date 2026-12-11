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

## 2. Invariant–covariant observation and joint uncertainty

The observer restricts the joint physical states on which the controller evaluates clearance.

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
\tag{2a}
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

Eliminating $W_1$ between rows two and three gives

$$
\begin{aligned}
 N(x)&=(1-3x)\ell_2-(1-2x)\ell_3,\\
 K(x)&=(1-3x)\ell_3-3x(1-2x)\ell_4,\\
 N(b)&=ioK(b),\qquad \Re(N(b)\overline{K(b)})=0 .
\end{aligned}
\tag{2b}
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
Recover $o=\Im(N(b)/K(b))$, $W_1$ from row two, $\rho$ from row one
and $W$ from its definition. This completes the identifiability proof for ideal data. The noisy
observer uses the undivided identity on the joint ellipsoid.

### Recursive joint error certificate

Let $\mathbf T=(T_1,\ldots,T_4)^\top$, $e=\hat Z-\mathbf T$, $A_J=\lambda(N-I)$ with ones on the first subdiagonal of $N$, $b_J=\lambda e_1$, $\delta v=\hat v-v$, $\delta r=r_m-r$. Then
$$
 \dot e=(A_J-irI)e+b_J e_\rho-\mathbf1\delta v-i\delta r\hat Z .
$$
Nominal propagation is the product of a common unit complex phase and $e^{-\lambda h}\sum_{j=0}^3(\lambda hN)^j/j!$. In the maximum of the four channel Euclidean norms the induced factor is
$M_4(h)=e^{-\lambda h}\sum_{j=0}^3(\lambda h)^j/j!$.
The last row attains this bound for equal initial channel errors.
Let $\|e\|_\infty=\max_j |e_j|$ and
$d_Z=\lambda\epsilon_\rho+u_v+\epsilon_r\|\hat Z\|_\infty$.
Variation of constants on $[a,t]$ gives
$$
 \|e(t)\|_\infty\le M_4(t-a)\|e(a)\|_\infty
      +\int_a^t M_4(t-s)d_Z(s)\,ds .
$$
Since $\int_0^\infty M_4(h)\,dh=4/\lambda$, the forced term is bounded
by $(4/\lambda)\sup_{a\le s\le t} d_Z(s)$. This gives input-to-state stability (ISS) with respect to the combined forcing. The moment error tends to zero
when this forcing vanishes asymptotically. Unique physical reconstruction
further requires an identifiable domain. The safety filter
uses the enclosing set even when several physical states share the data.

For $\mu_\rho,\mu_v,\mu_r>0$ with sum $\mu<2\lambda$, consider the Hermitian shape $P=P^*\succeq0$ and $e\in P^{1/2}\mathbb B_{\mathbb C^4}$, where $\mathbb B$ denotes a closed unit ball. Set
$$
\begin{aligned}
 \dot P={}&A_JP+PA_J^*+\mu P+\epsilon_\rho^2 b_Jb_J^*/\mu_\rho\\
 &+u_v^2\mathbf1\mathbf1^*/\mu_v+\epsilon_r^2\hat Z\hat Z^*/\mu_r .
\end{aligned}
$$
For $P\succ0$ put $y=P^{-1}e$. The derivative of $e^*P^{-1}e$ is
$2\Re(y^*\dot e)-y^*\dot P y$. The terms in $A_J$ cancel.
On the boundary $e^*y=1$, each common input
$v_k d_k$ contributes at most $\mu_k+|d_k|^2|y^*v_k|^2/\mu_k$
to the energy derivative. These terms are covered by $y^*\dot P y$,
and $2\Re(-ir e^*y)=0$. Positive-definite initial limits give the
closed ellipsoid for singular shapes.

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
Equation~(2a) becomes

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

A necessary condition follows immediately from (2b).
Let the row $l$ act by $l\mathbf T=N(b)-ioK(b)$. Since $l\mathbf T=0$,

$$
 |l\hat Z|^2\le lPl^* .
$$

This quadratic inequality in $o$ follows from $lH=0$ and
Cauchy–Schwarz. The joint restriction is (3).

**Lemma (Conditional prediction).** Suppose $P\succ0$ and $\operatorname{rank}H=2$. Put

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

Physical restrictions can shrink the disk. The rank
condition holds in the three-moment lemma since $H_2-H_1=-S_2\ne0$.
For singular $P$, (3) requires the residual to lie in
$\operatorname{range}P$ with squared $P^\dagger$-norm at most one.
Restrict (3)
to the physical prior before projection. The identifiability domain limits only the uniqueness claim.

### Consistency of the physical information state

Let $z$ contain both vehicles, their persistent parameters, sensor biases,
actuator states and the stop clock after braking.
Write $\Phi_h^u$ for their joint flow. Let $C_s$ consist of states
whose measured output, including bias, differs from the observation
by a member of the declared joint noise set $\mathcal N$. Use the
physical input that generated the observation. From a prior containing
the true state at admission $a$, intersect first with $C_a$ and evolve by

$$
\begin{aligned}
 \Theta_{t+\delta}=\{\Phi_\delta^u(z):\;&z\in\Theta_t,\\
 &\Phi_s^u(z)\in C_{t+s},\quad 0<s\le\delta\}.
\end{aligned}
$$

For a common applied prefix and $\mathcal X_t(h;u)=\Phi_h^u(\Theta_t)$,
let $(\mathsf S_\delta u)(h)=u(h+\delta)$. The shift obeys
$\mathsf S_s\mathsf S_\delta=\mathsf S_{s+\delta}$.
Composition of the physical flows gives

$$
\begin{aligned}
 z_{\rm true}(t+\delta)&\in\Theta_{t+\delta}\subseteq\mathcal X_t(\delta;u),\\
 \mathcal X_{t+\delta}(h;\mathsf S_\delta u)&\subseteq\mathcal X_t(h+\delta;u).
\end{aligned}
\tag{4}
$$

Every trajectory compatible with the same prior, inputs and measurements
satisfies the observer error equations with the same forcing bounds,
provided the initialization and bounds are uniform on that family.
Applying the comparisons to each such trajectory yields

$$
 \Theta_t\subseteq
 \{z:\ z_E\in E_t,\quad\hat Z-\mathbf T(z)
                \in P^{1/2}\mathbb B_{\mathbb C^4}\}.
$$

Intersecting the exact set with this enclosure leaves it unchanged.
The enclosure gives computable bounds on predictions. Successive
enclosures alone need not satisfy (4).
All projections below must cover the same joint family, including
compatible stopped targets.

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
near a corner. We next bound (6) for a whole family of poses.

#### From moment errors to vertex errors

Rigid motions preserve (5). Express each trajectory in
axes fixed at its own initial ego pose. All ego trajectories start at
the origin with zero heading and each target starts at its own $\rho$.
Common initial position and yaw errors cancel from clearance.

Fix a nominal target center $\hat p_T(h)$ and heading $\hat\psi_T(h)$
in these axes. Each nonempty disk in (3a) contributes a
center error bound $|m_h-\hat p_T(h)|+R_h$. Take a uniform upper bound
$r_T(h)$ over all compatible pairs, including the distances to every
compatible stopped center and the images for singular cases. Let
$\omega_T(h)$ bound circular heading error using (2a) on
the same physical family and the retained headings at rest. With $w(\alpha)=2\sin(\min(\pi,\alpha)/2)$,
the target vertex $c_\ell$ has position error at most

$$
 a_\ell^T(h)=r_T(h)+|c_\ell|w(\omega_T(h)).
$$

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
for an ego vertex $e_i$,

$$
\begin{aligned}
 a_i^E(h)={}&\int_0^h\big(b_v(s)+|\hat v(s)|w(\omega_E(s))\big)\,ds\\
            &+|e_i|w(\omega_E(h)).
\end{aligned}
$$

#### A continuous interval

Let $\mathcal B_E(h),\mathcal B_T(h)$ denote occupied rectangles.
On $I=[a,b]$ let $Z_m=\widehat{\mathcal B}_T(m)\oplus
(-\widehat{\mathcal B}_E(m))$ at either endpoint $m$. Each relative
vertex difference $D_{i\ell}$ has endpoint error at most
$a_m=\max_i a_i^E(m)+\max_\ell a_\ell^T(m)$. Suppose the relative
vertex velocities are absolutely continuous with
$|\ddot D_{i\ell}|\le M_I$ almost everywhere, uniformly over $\Theta_t$.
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
\tag{6a}
$$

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
suffixes, $\Phi_s^0(K_f)\subseteqK_f$. This
continuation assumes a realizable zero command and coverage by the
terminal model, including the target law and absorbing stop.
The following construction assumes the stated rolling dynamics throughout the tail.

**Terminal dissipation under neutral input.** Put $x=(v_y,r)^\top$, $D=\operatorname{diag}(m,I_z)$, $d=\sqrt{I_z/m}$ and $y=\sqrt{x^\top D x/m}$. Then $E=my^2/2$ is the lateral and yaw kinetic energy. Under zero input, the wheel lateral velocities are $w_i=b_i^\top x$ with $b_{\rm front}=(1,l_f)^\top$ and $b_{\rm rear}=(1,-l_r)^\top$. Multiplying the two Fiala equations by $v_y$ and $r$ gives
$$
 \dot E=\sum_i w_i F_{yi}-m v_x v_y r .
$$
The last term can have either sign. To bound it, fix a terminal region $0<v_x\le V_+$, $y\le Y$ with $Y>0$. Let $C_i$ and $D_i$ denote cornering stiffness and neutral lateral force capacity. At slip magnitude $s=|w_i|/v_x$ the modified Fiala force opposes $w_i$ with magnitude
$$
 f_i(s)=D_i\left[1-\big(1-\min\{C_i s/(3D_i),1\}\big)^3\right].
$$
This function is increasing up to saturation and concave with $f_i(0)=0$. Thus $f_i(s)/s$ is nonincreasing. With $l_i$ the respective axle distance, put $p_i=Y\sqrt{1+l_i^2/d^2}$ and $k_i=f_i(p_i/V_+)/p_i$. Since $|w_i|\le p_i$, one has $w_iF_{yi}\le-k_iw_i^2$, including at saturation. Consequently $\dot E\le-x^\top A(v_x)x$ with
$$
 A(v)=\sum_i k_i b_i b_i^\top+
          \tfrac12 m v\begin{bmatrix}0&1\\1&0\end{bmatrix}.
$$
It suffices to check $A(0),A(V_+)\succeq\lambda_f D$ for some $\lambda_f>0$, since $A$ is affine in $v$. The endpoint $v=0$ only evaluates the affine matrix bound. They give $\dot E\le-2\lambda_f E$ on the forward-rolling domain. The bounds must hold uniformly over the admitted parameter family.

The speed region itself admits a finite invariance test. Under neutral input $\dot v_x=-b(v_x)+v_y r$, where $b=F_d/m$. Bound $0\le b(v)\le\ell v$ on $[0,V_+]$ with $\ell<2\lambda_f$. Since $|v_y r|\le c y^2$, $c=1/(2d)$, define
$$
 S=v_x+\frac{cy^2}{2\lambda_f},\qquad Q=v_x-\frac{cy^2}{2\lambda_f-\ell}.
$$
Substitution gives $\dot S\le0$, $\dot Q\ge-\ell Q$ and $y(h)\le y(0)e^{-\lambda_f h}$. For $S(0)\le V_+$, $Q(0)>0$ and $y(0)\le Y$, comparison gives $0<Q(0)e^{-\ell h}\le Q(h)\le v_x(h)\le S(h)\le V_+$. On every finite time interval these bounds and $y(h)\le Y$ keep the rolling solution bounded and away from $v_x=0$, so it continues. If $\lambda_f\ge\ell$, $y(0)\le kQ(0)$ preserves the sideslip cone $|v_y|\le k v_x$. The remaining state and actuator limits must admit the same continuation.

#### Separation under neutral coasting

A transverse gap can remain positive during coasting. A longitudinal
gap can also persist when the target ahead moves away. To cover both
cases, bound how fast the ego footprint can advance along a given
direction.

Use a continuous lift of $\psi_E$. Since $|r|\le y/d$ and
$\dot y\le-\lambda_f y$ almost everywhere, the intervals

$$
 I(z)=[\psi_E-\Gamma,\psi_E+\Gamma],\qquad
 \Gamma=\frac{y}{d\lambda_f}<\frac{\pi}{2}
$$

are nested along the neutral flow. Indeed, the left endpoint is
nondecreasing and the right endpoint is nonincreasing.
For an offset $\varphi$ from a heading $\phi\in I(z)$ take
$n=e^{i(\phi+\varphi)}$ and define

$$
\begin{aligned}
 \sigma(z)&=S(z)[\cos\varphi]_+,\quad
 K=\frac{V_+}{d\lambda_f}+\sqrt{1+a_E^2/d^2},\\
 W_f(z)&=Ky/\lambda_f,\qquad a_E=\max_{x\in B_E}|x|.
\end{aligned}
$$

For an ego material point $x=p_E+s_E e_i$,
$\dot x=s_E(v+ir e_i)$. Its longitudinal projection is bounded by
$\sigma+V_+\Gamma$ because cosine is 1-Lipschitz. The remaining
projection is at most $|v_y|+a_E|r|\le y\sqrt{1+a_E^2/d^2}$.
Thus

$$
 \langle n,\dot x\rangle\le\sigma+Ky,\qquad
 \dot W_f\le-Ky,\qquad \dot\sigma\le0 .
\tag{7a}
$$

Let $U_E(z,n)$ denote the current maximum ego projection and define the
minimum future target projection in a frame moving at speed $\sigma$,

$$
 L_T^\sigma(z,n)=\inf_{s\ge0}
 \min_{x\in\mathcal B_T(s)}\{\langle n,x\rangle-\sigma s\}.
$$

For $n_\pm=e^{i(\psi_E+\varphi\pm\Gamma)}$, put

$$
\begin{aligned}
 F_\varphi(z)={}&
 \min_{n\in\{n_-,n_+\}}\{L_T^{\sigma(z)}(z,n)-U_E(z,n)\}\\
 &-W_f(z)-d_* .
\end{aligned}
\tag{7b}
$$

**Lemma (Moving separation).** On the invariant rolling domain above, with admissible neutral
continuation, $F_\varphi(z)\ge0$ for some $\varphi$ defines a
positively invariant subset of $K_f$.

**Proof.** For each future time $s$, both endpoint projections separate every
future target point from every current ego point by at least
$d_*+W_f(z)+\sigma(z)s$. Every intermediate unit direction is a
nonnegative combination of the endpoints with coefficient sum at
least one, since the arc width is below $\pi$. The same bound holds
throughout the arc, also when it is a singleton.

Put $z_h=\Phi_h^0(z)$ and keep $\varphi$ fixed. Each direction of
the new arc belonged to every earlier arc. For such a fixed $n$,
integrating (7a) and restricting the target infimum to
the remaining future give

$$
\begin{aligned}
 U_E(z_h,n)&\le U_E(z,n)+\sigma(z)h+W_f(z)-W_f(z_h),\\
 L_T^{\sigma(z_h)}(z_h,n)&\ge L_T^{\sigma(z)}(z,n)+\sigma(z)h .
\end{aligned}
$$

The second line uses $\sigma(z_h)\le\sigma(z)$. Subtraction gives
$F_\varphi(z_h)\ge F_\varphi(z)$, retaining the original nonnegative
surplus in the arc argument. At $s=0$ the projection gap implies
$g(z_h)\ge d_*$ by (5). $\square$

The offset is a geometric witness. Different states may use different
offsets under the same command $u_f=0$. For $\varphi=\pm\pi/2$ the
frame is stationary. For $\varphi=0$, $y=0$ and a collinear target
ahead moving at constant speed $V\ge v_x$, the test reduces to the
current longitudinal gap exceeding or equaling $d_*$.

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
 \mathcal X_t(H;u)\subseteqK_f,\qquad u(h)=0\quad(h\ge H).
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

We use a trajectory-wise barrier condition on information states.
From each feasible state a common control must keep the value
nonincreasing along every compatible observation trajectory, with
upper right derivative at most the negative current deficit. Its zero level must imply the
design clearance and be controlled invariant.

**Main theorem (Value function barrier).** Under (4), continuous footprint motion,
admissibility under restriction, invariant continuation
(7) and attainment of (8),
$\mathcal V(\cdot,T)$ is a trajectory-wise output-feedback control
barrier function on its feasible domain.

**Proof.** Execute a prefix of duration $\delta$ of any feasible $u$.
The shift $\mathsf S_\delta u$ is zero from $[H-\delta]_+$ onward.
By (4) and terminal invariance it is feasible
for any new horizon $T'\ge[H-\delta]_+$. At equal physical times
(4) restricts the infimum in (6)
to a subset. Thus
$c_{t+\delta}(h;\mathsf S_\delta u)\le c_t(h+\delta;u)$.
Integrating proves the single shift inequality

$$
 D_{t+\delta}(\mathsf S_\delta u)+\int_0^\delta c_t(h;u)\,dh\le D_t(u).
\tag{9}
$$

This proves recursive feasibility. For a primary minimizer $u^\star$
and $T'=T$ it gives

$$
 \mathcal V(\Theta_{t+\delta},T)+\int_0^\delta c_t(h;u^\star)\,dh
 \le\mathcal V(\Theta_t,T).
$$

Each individual deficit is continuous. Their supremum $c_t$ is
lower semicontinuous, so division by $\delta$ and the upper limit
as $\delta\downarrow0$ give $D^+\mathcal V\le-c_t(0;u^\star)$
along the executed plan. A strict shortfall on any compatible
trajectory would persist on an interval of positive length. Hence
value zero ensures $g\ge d_*$, and nonnegativity and descent
preserve that level. $\square$

### One budget for feasible plans

For a feasible control reaching $K_f$, let $\xi_t(h)$ be
an integrable upper bound on $c_t(h;u)$, zero from handoff onward.
For a partition of $[0,H)$ into intervals $I$, (6a) gives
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

The restricted pair meets this cap with equality. Hence the cap lies
above or at the primary infimum and preserves every primary minimizer.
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

**Corollary (Peak shortfall).** Suppose also $g(z(a))\ge d_*$ and the same $L_g>0$ bounds the
clearance Lipschitz constant on the realized prefix and on the
remaining certified trajectory from the true state until it regains
$d_*$. Then

$$
 g(z(t))\ge d_*-\sqrt{L_g B_a}.
\tag{12}
$$

In particular, $L_gB_a<d_*^2$ precludes contact.

**Proof.** Let $q=[d_*-g(z(t))]_+>0$. Reaching this shortfall from zero takes
at least $q/L_g$. Returning to zero on the feasible continuation
also takes at least $q/L_g$, and terminal inclusion guarantees
recovery. At distance $s\in[0,q/L_g]$ in either time direction
the shortfall is at least $q-L_gs$. Thus

$$
 C(t)\ge\frac{q^2}{2L_g},\qquad B_{\rm rem}(t)\ge\frac{q^2}{2L_g}.
$$

The second triangle uses the certified continuation available at $t$,
independently of later plan changes. Adding and using (11)
gives (12). $\square$

A sufficient rate is
$L_g=V_E^++V_T^++a_E r_E^++a_T r_T^+$, where $V_i^+$ and $r_i^+$
bound center speed and absolute yaw rate, and $a_i$ is the maximum
corner radius. Indeed every
relative vertex projection has this Lipschitz bound and taking minima
and maxima preserves it. Bounds are needed only up to recovery on
the chosen continuation. Zero initial budget
preserves $d_*$ by continuity without a rate assumption. A positive
budget alone permits contact. The guarantee covers the encounter
while the model and sensing assumptions hold. Confirmed departure
ends the encounter and a later one requires fresh admission.
