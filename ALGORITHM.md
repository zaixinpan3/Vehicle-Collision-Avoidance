# Output-feedback collision avoidance of two rectangles during a positive-speed encounter

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position continuously within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. Their dynamics reference points may be offset from their geometric centers. The analysis concerns forward rolling ego motion and identifies target motion on positive-speed arcs.

Write $e(\theta)=(\cos\theta,\sin\theta)^\top$, $J(x,y)=(-y,x)$, $R(\theta)=[e(\theta),Je(\theta)]$ and $[x]_+=\max(x,0)$. Norms are Euclidean. Time is continuous.

For the ego vehicle let $x_E=(p,\psi,v,r)$, where $v$ is body velocity and $r$ is yaw rate. Under steering and longitudinal input $u=(\delta,b)$ the rolling single-track model has the form
$$
 \dot p=R(\psi)v,\qquad \dot\psi=r,\qquad (\dot v,\dot r)=f^\vartheta(v,r,u).
$$
Here $f^\vartheta$ is the nonlinear tire-force field with fixed physical parameters $\vartheta$. Admissible inputs respect the actuator constraints and yield unique trajectories in the physical domain. Any actuator state enters the joint state.

Let $p_T,V,\gamma,A,\kappa$ denote target position, speed, course, tangential acceleration and curvature. For known rear reference distance $l_T$ and constant sideslip $|\beta|<\pi/2$, $\kappa=\sin\beta/l_T$ and body heading is $\psi_T=\gamma-\beta$. The moving target obeys
$$
 \dot p_T=V e(\gamma),\qquad \dot V=A,\qquad \dot\gamma=\kappa V,\qquad
 \dot A=\dot\kappa=0. \tag{1}
$$
At its absorbing stop the target holds the pose reached at $V=0$. The same motion law defines the observer dynamics and the target flow over the prediction horizon. From a moving state let $s(h)=\int_0^h[V+A\tau]_+\,d\tau$. Integrating $dp_T/ds=e(\gamma+\kappa s)$ up to this arc length gives the exact world-frame flow
$$
 p_T(h)=p_T(0)+s(h)\operatorname{sinc}(\kappa s(h)/2)\,e(\gamma+\kappa s(h)/2),\qquad
 \psi_T(h)=\gamma+\kappa s(h)-\beta ,
$$
where $\operatorname{sinc}(x)=\sin(x)/x$ by continuous extension at zero. For an initially absorbed target take $s=0$ and keep its pose. Conditional on the joint state, this flow is independent of the ego input.

### Relative motion in the measured coordinates

Put $\rho=R(\psi)^\top(p_T-p)$ and $Q=R(\psi)^\top R(\psi_T)$. The measured target quantity is $\rho$.

Let $q=R(\psi)^\top\dot p_T$, $s_B=R(\psi)^\top\ddot p_T$, $d_B=q/V$, $\Omega=\kappa V$, and write $\nabla_r z=\dot z+rJz$ for differentiation of a world vector expressed in rotating ego axes. Then $s_B=A d_B+V\Omega Jd_B$ and $\nabla_r d_B=\Omega Jd_B$. Since $\dot\Omega=\kappa A$, differentiation gives the following Cartesian nonlinear relative motion model (NRMM).
$$
 \nabla_r\rho=q-v,\qquad \nabla_r q=s_B,\qquad
 \nabla_r s_B=-\Omega^2q+3A\Omega Jd_B. \tag{2}
$$
Conversely, for $V=\|q\|>0$ recover $A=d_B^\top s_B$, $N=(Jd_B)^\top s_B$, $\Omega=N/V$ and $\kappa=N/V^2$. Along (2), $\dot V=A$, $\dot A=\Omega N-\Omega^2 V=0$ and $\dot N=-A\Omega+3A\Omega=2A\Omega$, hence $\dot\kappa=0$. The physical body yaw is $\psi_T=\psi+\arg q-\arcsin(l_T\kappa)$ modulo $2\pi$. Substitution recovers (1), the same relative-position output and the same four body corners for every admissible ego input. These maps give a bijection of moving trajectories on $|l_T\kappa|<1$. At an absorbing stop the pose is supplied by the forward motion law.

## 2. High-gain observation and joint uncertainty

The target point estimate follows the NRMM with position feedback. Its error bound restricts the joint physical states on which the controller evaluates clearance.

At the current time $t$ let $z$ contain the ego and target states, persistent parameters, actuator state and any sensor bias $\eta$. The current joint physical domain imposes $V\ge0$, $|l_T\kappa|<1$ and $\beta=\arcsin(l_T\kappa)$. Relative position, ego position, yaw rate and body-frame inertial acceleration obey
$$
 \begin{aligned}
 y_\rho&=R(\psi_z)^\top(p_{T,z}-p_z)+\eta_\rho+n_\rho,&
 y_p&=p_z+\eta_p+n_p,\\
 y_r&=r_z+\eta_r+n_r,&
 y_a&=\dot v_z+r_zJv_z+\eta_a+n_a .
 \end{aligned}
$$
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. Relative position is available throughout the in-range encounter.

### Ego velocity, heading and their uncertainty

Write $w=R(\psi)v$ for ego inertial velocity. After bias compensation write the GNSS, accelerometer and gyro outputs as $p_m,a_m,r_m$, with residual radii $\epsilon_p,\epsilon_a,\epsilon_r$. The identity $\dot w=R(\psi)a^B$ gives a position innovation for velocity. With $k_1,k_2>0$ define
$$
 \dot z_p=\hat w+k_1(p_m-z_p),\qquad
 \dot{\hat w}=R(\hat\psi)a_m+k_2(p_m-z_p).
$$
Let $v_m$ denote the ego body-velocity correction derived from the current inertial-velocity estimate and measured force balance, and $c$ its course direction corrected for body sideslip. Both are functions of the available ego information. With positive gains the ego observer satisfies
$$
 \hat r=r_m,\qquad
 \dot{\hat\psi}=r_m+k_\psi(Je(\hat\psi))^\top c,\qquad
 \dot{\hat v}=a_m-r_m J\hat v+k_v(v_m-\hat v),\qquad
 \dot{\hat p}=\hat w+k_p(p_m-\hat p).
$$
Assume a known ego initial condition $x_E^0=(p_0,\psi_0,v_0,r_0)$ at $t_0$. Initialize
$$
 E_{t_0}=\{x_E^0\},\quad z_p(t_0)=\hat p(t_0)=p_0,\quad
 \hat w(t_0)=R(\psi_0)v_0,\quad
 (\hat\psi,\hat v,\hat r)(t_0)=(\psi_0,v_0,r_0).
$$
The gyro output supplies $\hat r$ for $t>t_0$. The target retains its radar-conditioned prior.

To enclose the uncertainty, let $d_\psi$ bound circular distance from $\hat\psi$ and let $e=(p-z_p,w-\hat w)$. Direct subtraction gives
$$
\dot e=(F\otimes I_2)e+
 \binom{-k_1 n_p}{-k_2 n_p+d_a},\quad
 F=\begin{bmatrix}-k_1&1\\-k_2&0\end{bmatrix},\qquad
 \|d_a\|\le \epsilon_a+2\|a_m\|\sin(d_\psi/2).
$$
Here $n_p=p_m-p$. The matrix $F$ is Hurwitz. Starting at zero error, its forced response bounds the inertial velocity error for any sound heading radius $d_\psi\in[0,\pi]$. Let $\psi_g(t)=\psi_0+\int_{t_0}^t r_m(s)\,ds$. Integration of $|r-r_m|\le\epsilon_r$ bounds the circular distance from $\psi$ to $\psi_g$. The triangle inequality then gives a radius about the corrected estimate,
$$
 d_\psi(t)=\min\{\pi,\ \epsilon_r(t-t_0)+\operatorname{dist}_{\mathbb S^1}(\psi_g(t),\hat\psi(t))\}.
$$

For a bounded rolling domain let $V_E^+$ bound $\|v\|$ and $d_m(t)$ bound $\|v-v_m\|$ over body velocities consistent with the ego measurements. Subtracting the observer equation cancels the skew term in the norm derivative and gives
$$
 D^+\|v-\hat v\|\le-k_v\|v-\hat v\|+\epsilon_a+\epsilon_r V_E^++k_v d_m(t).
$$
With exact ego initialization, comparison bounds $\|v-\hat v\|$ by the forced response of this scalar inequality. Together with $\|p-p_m\|\le\epsilon_p$, the heading radius and $|r-r_m|\le\epsilon_r$, this gives an enclosure $x_E(t)\in E_t$. Denote its bounds on $\|v-\hat v\|$ and $|r-\hat r|$ by $\bar v_e(t)$ and $\bar r_e(t)$, respectively.

### A position innovation for the NRMM

Let $X=(\rho,q,s_B)$ in ego axes as in (2), and write $\phi(q,s_B)=-\Omega^2q+3A\Omega Jq/\|q\|$. Use the ego observer outputs $\hat v,\hat r$ above. With $d=y_\rho-\hat\eta_\rho-\hat\rho$ and $\nabla_{\hat r}=\tfrac{d}{dt}+\hat rJ$, choose a bandwidth $\omega>0$ and a shape $\ell$ such that $s^3+\ell_1s^2+\ell_2s+\ell_3$ is Hurwitz. The point observer is
$$
\begin{aligned}
\nabla_{\hat r}\hat\rho&=\hat q-\hat v+\omega\ell_1d,\\
\nabla_{\hat r}\hat q&=\hat s_B+\omega^2\ell_2d,\\
\nabla_{\hat r}\hat s_B&=\phi(\hat q,\hat s_B)+\omega^3\ell_3d .
\end{aligned}\tag{2a}
$$
On a moving arc, $\hat V=\|\hat q\|$, $\hat A=\hat q^\top\hat s_B/\hat V$, and $\hat\kappa=\det(\hat q,\hat s_B)/\hat V^3$. For a physically admissible estimate, $\hat\beta=\arcsin(l_T\hat\kappa)$. Starting (1) at the current estimate gives the nominal target forecast. The feedback in (2a) uses the instantaneous position residual. Relative and inertial NRMMs in high-gain observer coordinates have also been studied by [Sharma, Alai and Rajamani](https://doi.org/10.1016/j.trc.2025.105411).

### A bound during the encounter

Use a compact moving region with speed bounded away from zero. Assume the true and estimated arguments of $\phi$ admit incremental slopes $(D_q,D_s)$ from a bounded family on that region, so $\Delta\phi=D_q(q-\hat q)+D_s(s_B-\hat s_B)$. A differentiable extension agreeing with the physical field on the region and bounded in derivative on the connecting segments suffices. The bound below applies while these premises hold. Let $e=X-\hat X$, $S=\operatorname{diag}(1,\omega^{-1},\omega^{-2})$, $z_e=(S\otimes I_2)e$, and let $e_i$ be the coordinate columns of $\mathbb R^3$. Write $C=e_1^\top$ and $A_0=e_1e_2^\top+e_2e_3^\top$. Subtracting (2a) from (2) yields
$$
\begin{aligned}
\dot z_e&=[F_\omega-I_3\otimes\hat rJ]z_e+d_e,\\
F_\omega&=\omega(A_0-\ell C)\otimes I_2
 +(e_3\otimes I_2)[\,0,\ \omega^{-1}D_q,\ D_s\,],\\
d_e&=e_1\otimes(\hat v-v)+(\hat r-r)(S\otimes J)X
       -\omega\,\ell\otimes(n_\rho+\eta_\rho-\hat\eta_\rho).
\end{aligned}\tag{2b}
$$
Choose $P=P^\top\succ0$, $M=P\otimes I_2$ and $\lambda>0$ such that $F_\omega^\top M+MF_\omega\preceq-2\lambda M$ for all admissible slopes. Such a design exists for sufficiently large $\omega$ on a fixed bounded slope family: solve $(A_0-\ell C)^\top P+P(A_0-\ell C)=-I_3$. The nominal dissipation is then $-\omega I_6$, while the slope term is bounded independently of $\omega\ge1$. Increasing bandwidth also increases noise injection.

Let $\|x\|_M=\sqrt{x^\top Mx}$. Since $J^\top=-J$, the common rotation contributes exactly zero to $\tfrac{d}{dt}\|z_e\|_M^2$. If $\bar v_e,\bar r_e,\bar n$ bound respectively the ego-velocity error, yaw-rate error and effective radar residual, one may take
$$
b(t)=\sqrt{P_{11}}\,\bar v_e+
\bar r_e\sup_{X\ {\rm admissible}}\|(S\otimes J)X\|_M+
\omega\sqrt{\ell^\top P\ell}\,\bar n .
$$

Cauchy--Schwarz gives $D^+\|z_e\|_M\le-\lambda\|z_e\|_M+b(t)$. Let $R_a$ bound the initial scaled target error at encounter time $a$. Comparison gives the input-to-state stability (ISS) estimate
$$
 \begin{aligned}
 \|z_e(t)\|_M &\le R(t)
 = e^{-\lambda(t-a)}R_a+\int_a^t e^{-\lambda(t-s)} b(s)\,ds\\
 &\le e^{-\lambda(t-a)}R_a
       +\frac{1-e^{-\lambda(t-a)}}{\lambda}\,\|b\|_{L^\infty([a,t])}.
 \end{aligned}\tag{2c}
$$
This bounds target estimation error relative to ego estimation errors and effective radar noise on the declared moving domain. A known initial ego state gives zero initial ego error. The target prior must enclose all initial motions compatible with its first measured position.

## 3. From ISS to a joint prediction

Let $z$ denote a joint physical state and $\Phi_h^u(z)$ its flow under a common admissible input. It carries the same persistent parameters through the encounter. At time $s$, let $C_s$ contain the states consistent with the current output and observer bounds. With $H$ the bias-inclusive sensor map above, its restriction to the moving observer domain is
$$
 C_s=\left\{z:\ x_{E,z}\in E_s,\quad y(s)-H(z,u^-)\in\mathcal N,\quad
 \|(S\otimes I_2)(X_z-\hat X(s))\|_M\le R(s)\right\}. \tag{3}
$$
Here $u^-$ denotes the applied input that generated the observation. Outside the moving observer domain, retain the admissible physical images consistent with the sensors, including the pose at an absorbing stop.

Starting from a joint prior containing the truth, propagate under the applied input and restrict by $C_s$ as measurements arrive continuously. In particular, for a prefix $u$ of duration $\delta$ this evolution is
$$
 \Theta_{t+\delta}=\left\{\Phi^u_\delta(z):z\in\Theta_t,\quad
 \Phi^u_s(z)\in C_{t+s}\ \text{for all }s\in(0,\delta]\right\}.
$$
The true state satisfies each restriction. Let $\mathcal X_t(h;u)=\Phi^u_h(\Theta_t)$ and $u_{\rm tail}(s)=u(\delta+s)$. Composition of flows gives
$$
 \Theta_{t+\delta}\subseteq\mathcal X_t(\delta;u),\qquad
 \mathcal X_{t+\delta}(h;u_{\rm tail})\subseteq\mathcal X_t(\delta+h;u),
 \quad 0\le h\le T-\delta. \tag{4}
$$
The ISS bound establishes containment of the true moving target in (3). Restriction of the propagated joint set establishes (4). A pair of true-state enclosures with different centers need not be nested.

## 4. Robust clearance and terminal continuation

Write $B_i=o_i+B_0$ with $B_0=[-a_L,a_L]\times[-a_W,a_W]$ for $i=E,T$. In ego axes the center displacement is $c=\rho+Qo_T-o_E$. The set of center displacements giving contact or overlap is $Z(Q)=B_0\oplus QB_0$, since $-B_0=B_0$. It is the sum of four segments along the two body frames, generically an octagon. Its support in direction $n$ is $h_0(n)+h_0(Q^\top n)$, where $h_0(n)=a_L|n_1|+a_W|n_2|$. Hence the signed Euclidean clearance is
$$
 g(c,Q)=\max_{\|n\|=1}
 \big\{n^\top c-h_0(n)-h_0(Q^\top n)\big\}. \tag{5}
$$
Outside $Z$, the projection of $c$ onto $Z$ gives an attaining unit normal. Inside $Z$, the minimum supporting-plane slack equals the radius of the largest disk centered at $c$ in $Z$, giving the negative distance to the boundary. Contact gives zero.

Explicitly let $P$ have rows $e_1^\top,-e_1^\top,e_2^\top,-e_2^\top$ for the Cartesian basis, and $k=(a_L,a_L,a_W,a_W)^\top$. Linear-program support duality gives the equivalent maximization of $n^\top c-k^\top(\lambda+\mu)$ over
$$
 \|n\|=1,\quad P^\top\lambda=n,\quad P^\top\mu=Q^\top n,\quad
 \lambda,\mu\ge0 .
$$
For a candidate common input $u$, let $(c_z(h;u),Q_z(h;u))$ be the relative pose at time $t+h$ expressed by its center displacement and orientation. The robust gap is
$$
 G_t(h;u)=\inf_{z\in\Theta_t} g(c_z(h;u),Q_z(h;u)). \tag{6}
$$

Each joint state and time admits its own separating normal. The actuator input is common to every state in $\Theta_t$.

A sufficient clearance bound follows from one such dual direction. At a fixed prediction time and input, let $D_{ij}(z)$ be target vertex $j$ minus ego vertex $i$, in a common frame. Suppose $D_{ij}(z)-\bar D_{ij}\in U_{ij}$ for every compatible $z$, where $\bar D_{ij}$ is its nominal value. For any unit $n$, the support $h_U(q)=\sup_{v\in U}q^\top v$ gives
$$
 G_t(h;u)\ \ge\ \inf_{z\in\Theta_t}\min_{i,j}n^\top D_{ij}(z)
 \ \ge\ \min_{i,j}\{n^\top\bar D_{ij}-h_{U_{ij}}(-n)\}. \tag{6a}
$$
Let $\mathcal D$ be the closed convex hull of the relative vertex differences over the compatible states. Taking a convex hull preserves the infimum of a linear functional. Projection of the origin onto $\mathcal D$ therefore gives
$$
\operatorname{dist}(0,\mathcal D)=\max_{\|n\|=1}\inf_{d\in\mathcal D} n^\top d,\qquad 0\notin\mathcal D .
$$
The unit vector toward the projection attains the maximum. When the hull contains the origin, a common strict separator may fail even for disjoint rectangles in every hypothesis.

**From observer error to clearance.** Express each motion in axes fixed at its own initial ego pose. In these coordinates the initial ego pose is the origin with heading zero, and the target starts at $\rho$. Common translation and yaw cancel exactly. A unit direction in these axes provides a valid geometric witness in each hypothesis.

Write the NRMM blocks as $(\rho,q,f)$, with $f$ the initial target inertial acceleration in these axes. The ISS ellipsoid gives their Euclidean error radii directly,
$$
 r_i=R(t)\,\omega^{i-1}\sqrt{(P^{-1})_{ii}},\qquad i=1,2,3 .
$$
Here $P$ is the observer metric factor. Each block support is the dual norm of the corresponding coordinate functional. On a moving initial section let $V,\hat V\ge v_->0$ and $|\kappa|,|\hat\kappa|\le k_+<1/l_T$. For $d=q/V$, both $A=d^\top f$ and $N=(Jd)^\top f$ have error at most $b_A$ below. The identity $\|q-\hat q\|^2=(V-\hat V)^2+V\hat V\|d-\hat d\|^2$ bounds the chord and angle errors by $b_d$ and $b_\gamma$. Applying the mean value theorem to $\kappa=N/V^2$ and $\beta=\arcsin(l_T\kappa)$ gives
$$
\begin{aligned}
 b_d&=\min(2,r_2/v_-),\quad b_\gamma=2\arcsin(b_d/2),\\
 b_A&=r_3+\|\hat f\|b_d,\\
 b_\kappa&=b_A/v_-^2+2\|\hat f\|r_2/v_-^3,\\
 b_\beta&=l_T b_\kappa/\sqrt{1-(l_T k_+)^2}.
\end{aligned}
$$
The observer alone supplies $v_-=\hat V-r_2$ and $k_+=|\hat\kappa|+b_\kappa$ when these satisfy the two chart inequalities. Known physical bounds may tighten them.

Let $\hat s$ be the nominal arc length at $h$. The positive part is 1-Lipschitz, so $|s-\hat s|\le b_s=hr_2+h^2 b_A/2$, including different future stopping times. At arc coordinate $x$ the course angles differ by at most $b_\gamma+x b_\kappa$. Integrating the direction difference up to $\hat s$ and bounding the unmatched length by $b_s$ gives a displacement allowance $b_p$. The body heading allowance follows from $\psi_T=\gamma+\kappa s-\beta$ with $\gamma$ the initial course,
$$
\begin{aligned}
 b_p&=b_s+\hat s b_\gamma+\tfrac12\hat s^2 b_\kappa,\\
 b_\psi&=b_\gamma+k_+b_s+\hat s b_\kappa+b_\beta .
\end{aligned}
$$
Put $w(b)=2\sin(\min\{\pi,b\}/2)$. For a target vertex $c_j$ in body coordinates the allowance beyond initial translation is $a^T_j=b_p+\|c_j\|w(b_\psi)$. For an initially absorbed section use its position radius and heading allowance from its constant pose enclosure. A bound must cover each section present in the prior.

For the ego motion, collect body velocity, yaw rate and uncertain parameters or actuator states in $y$ with $\dot y=f_y(y,u)$. Persistent parameters have zero derivative. In a fixed norm let $e_0$ enclose the initial error from the ego observer and the parameter and actuator priors. On a domain containing the predictions with incremental Lipschitz bound $L$ for $f_y$, Grönwall gives $e(h)=e_0\exp(Lh)$. A uniform Jacobian norm bound on connecting segments suffices on a smooth chart. Let $b_v,b_r$ be $e(h)$ times the operator norms of the velocity and yaw-rate projections. Then $b_\theta(h)=\int_0^h b_r(x)\,dx$ bounds the relative change in heading error from the frame origin. Integrating the difference of the two rotated velocities gives an allowance for each body vertex $e_i$,
$$
\begin{aligned}
 a_i^E(h)={}&\int_0^h\big(b_v(x)+\|\hat v(x)\|w(b_\theta(x))\big)\,dx\\
 &+\|e_i\|w(b_\theta(h)).
\end{aligned}
$$
At time $h$ let $t_j$ be the nominal target vertex relative to its initial reference point, and $p_i$ the nominal ego vertex in the initial axes. For any unit $n$ the projection bound now reads
$$
\begin{aligned}
 H(h,n)={}&n^\top\hat\rho-r_1+\min_j(n^\top t_j-a^T_j)\\
 &-\max_i(n^\top p_i+a^E_i)\ \le G_t(h;u).
\end{aligned}
$$
Four target and four ego projections suffice given the radii. The separate block bounds can lose correlations within the ISS ellipsoid. For design clearance $d_*>0$, if an admissible input satisfies terminal inclusion and a measurable witness yields $H(h,n(h))>0$ throughout, then the slack $\xi(h)=[d_*-H(h,n(h))]_+$ gives
$$
 \int_0^T[d_*-G_t(h;u)]_+\,dh\ \le\ \int_0^T\xi(h)\,dh .
$$
This bound applies to a fixed input and requires an ego incremental bound valid over the forecast. Its decrease under continuation is a separate condition derived below.

On any interval $[a,b]$ use the same unit witness $n$ at both ends in the fixed prediction axes. Suppose each projected vertex difference $f_{ij}=n^\top D_{ij}$ has absolutely continuous velocity and $|\ddot f_{ij}|\le M_2$ almost everywhere, uniformly over the compatible trajectories. Each body's material-point acceleration is bounded by $\|\ddot p\|+\|c\|(|\dot r|+r^2)$, so the sum of the two body bounds suffices. With $H_a,H_b$ endpoint lower bounds for all the projected differences and $\theta=(h-a)/(b-a)$, concavity of $f_{ij}(h)-M_2h^2/2$ gives
$$
 G_t(h;u)\ge(1-\theta)H_a+\theta H_b-\tfrac{M_2}{2}(h-a)(b-h).
$$
Thus $\min(H_a,H_b)-M_2(b-a)^2/8$ bounds clearance on the whole interval. This argument permits jumps in acceleration with continuous velocity. Across a velocity reset separate interval bounds are required.

For design clearance $d_*>0$, choose the realizable constant terminal input $u_f=(0,b_f)$, $|b_f|<1$. Let $\mathcal A_f$ contain states admitting the handoff to $u_f$ and an admissible forward flow under it. With $g(z)$ denoting (5) at the relative pose of $z$, define
$$
 K_f=\{z\in\mathcal A_f:\ g(\Phi_h^{u_f}(z))\ge d_*\quad\forall h\ge0\}. \tag{7}
$$
For $z\in K_f$ and $s,h\ge0$, the suffix remains admissible and $g(\Phi_h^{u_f}(\Phi_s^{u_f}(z)))=g(\Phi_{s+h}^{u_f}(z))\ge d_*$. Hence $\Phi_s^{u_f}(K_f)\subseteq K_f$. Every nonempty information set contained in $K_f$ has this common continuation.

**A terminal component with interior.** Consider the common neutral input $u_f=0$. For the terminal handoff use the coasting model on $0<v_x\le v_\ell$,
$$
 \dot v_x=-b(v_x)+v_y r,\qquad \dot v_y=-v_y/\tau,\qquad \dot r=-r/\tau .
$$
Here $\tau>0$, $b=F_d/m$ is the road-load deceleration, and pose follows the same rigid-body kinematics. Assume compatible actuation and that this terminal model applies on the handoff domain. The moving observer is required only on its own stated domain. Suppose $0\le b(v)\le\ell v$ there with $\ell<2/\tau$. Define
$$
 S=v_x+\tfrac{\tau}{2}|v_y r|,\qquad Q_f=v_x-\frac{|v_y r|}{2/\tau-\ell}.
$$
Since $|v_y r|$ decays at rate $2/\tau$, $\dot S\le0$ and $\dot Q_f\ge-\ell Q_f$. Hence $S\le v_\ell$ and $Q_f>0$ keep the coast in $0<v_x\le v_\ell$ at every finite time. Lateral speed and yaw-rate caps persist by exponential decay. If a body-sideslip limit $|v_y|\le k v_x$ is required, $|v_y|\le k Q_f$ suffices and persists when $\ell\le1/\tau$.

The angle $\psi_\infty=\psi_E+\tau r$ is constant because $\dot\psi_E=r$. Set $n=Je(\psi_\infty)$ and let $I_E=[l_E,u_E]$ be the projection of the current ego rectangle on $n$. For any ego material point $x=p_E+R(\psi_E)c$, with $a=\max_{c\in B_E}\|c\|$ measured from the dynamics reference point,
$$
 |n^\top\dot x|\le |v_y|+(v_\ell\tau+a)|r| .
$$
Indeed the longitudinal component contributes at most $v_x|\sin(\tau r)|$, and rotation contributes at most $a|r|$. The remaining integral of the right-hand side is exactly
$$
 W=\tau|v_y|+\tau(v_\ell\tau+a)|r|.
$$
Thus $u_E+W$ cannot increase and $l_E-W$ cannot decrease. The expanded interval $[l_E-W,u_E+W]$ contains all future ego projections and is nested along the coast.

Let $I_T=[l_T',u_T']$ be the interval of all future target projections on the same fixed $n$. For a stopped target it is the footprint projection. For a straight moving target add the projected remaining path segment or ray to that projection. Its remaining length is $V^2/(-2A)$ for $A<0$ and unbounded otherwise. For $\kappa\ne0$ each vertex $c_j$ follows
$$
 x_j(s)=O+R(\psi_T+\kappa s)\big(c_j-Je(\beta)/\kappa\big),
 \qquad O=p_T+Je(\gamma)/\kappa .
$$
On a finite arc the extremes of $n^\top x_j$ occur at endpoints or at alignment of the rotating radius with $\pm n$. On a full turn they are $n^\top O\pm\|c_j-Je(\beta)/\kappa\|$. Taking the extrema over four vertices gives $I_T$, which shrinks by restriction of the future.

On the admissible coasting domain define
$$
 F(z)=\max\{l_T'-u_E,\ l_E-u_T'\}-W-d_* .
$$
Both projected envelopes are nested. Consequently $F$ is nondecreasing and $F\ge0$ guarantees rectangle clearance at least $d_*$. This proves positive invariance of $K_0=\{S\le v_\ell,\ Q_f>0,\ F\ge0\}$ with the stated handoff conditions. The straight rolling case has $W=0$.

The component has interior in the vehicle motion coordinates. For example, take $0<v_x<v_\ell$, a braking target with $V>0$, and enough lateral separation that $F>0$. The finite-arc extrema are continuous in the initial state, including at zero curvature by the arc-length flow. All three strict inequalities persist in a neighborhood with nonzero $v_y$ and $r$ of either sign. Small terminal uncertainty sets can therefore fit inside $K_0$. An admissible finite prefix reaching it with clearance at least $d_*$ gives membership in $K_f$ by concatenation. A uniform strict prefix margin and an endpoint in the interior persist for nearby initial states by continuous dependence. In particular, a faster straight neutral coast with zero lateral slip preserves its lateral footprint. If its original lateral separation certificate holds and the passive load is strictly positive on the compact speed interval down to $v_\ell$, it reaches the coasting component in finite time. Reachability from a specified initial information set still requires a feasible common input.

## 5. Predictive barrier

For a horizon $T>0$, let $\mathcal U_t(T)$ consist of common inputs admissible for every $z\in\Theta_t$ such that
$$
 G_t(h;u)>0\quad(0\le h\le T),\qquad \mathcal X_t(T;u)\subseteq K_f .
$$
Physical noncontact is required throughout. The nonnegative slack $\xi(h)$ allows loss of the design clearance while the footprints remain separated.

The guarantee covers the active encounter. A departure ends it once the measurements and joint information establish that the target is outside sensing range. A later detection requires feasible admission for the new encounter. While the encounter is active, (7) supplies a common continuation even for trajectories on which departure has yet to be established.

With $G_t$ from (6), the minimum required common slack is $c_t(h;u)=[d_*-G_t(h;u)]_+$. For bounded measurable deficits the continuous predictive barrier is
$$
 \begin{aligned}
 D_t(u)&=\int_0^T c_t(h;u)\,dh,\\
 \mathcal V_t(T)&=\inf_{\substack{u\in\mathcal U_t(T),\ \xi\ge0\\
                               G_t(h;u)+\xi(h)\ge d_*\ \forall h}}
                       \int_0^T\xi(h)\,dh
             =\inf_{u\in\mathcal U_t(T)}D_t(u).
 \end{aligned} \tag{8}
$$
The equality follows by taking $\xi=c_t$ for each input. The feasible family enforces physical noncontact, $g>0$. Slack spends the design margin. An empty family has value $+\infty$. The primary criterion uses the accumulated safety deficit in the predictive-barrier construction of Huang, Wang, Margellos and Goulart. [Predictive Control Barrier Functions](https://arxiv.org/abs/2502.08400)

When the primary minimum is attained, choose among its minimizers the input minimizing $\int_0^T(u-\bar u_t)^\top W(u-\bar u_t)\,dh$, where $W\succ0$ and $\bar u_t$ is the nominal path-following CLF command forecast. This tie-break preserves the minimum deficit.

## 6. Recursive feasibility and deficit decrease

**Theorem.** Suppose the initial joint information contains the truth and admits a feasible plan. Assume the stated motion and sensor bounds, the joint inclusion (4), the terminal continuation (7), and an admissible input class closed under restriction and terminal concatenation. Execute a prefix of length $0<\delta\le T$ of any $u\in\mathcal U_t(T)$. For every $T'>0$ with $T'\ge T-\delta$, a plan $u'\in\mathcal U_{t+\delta}(T')$ exists with
$$
 D_{t+\delta}(u')\le D_t(u)-\int_0^\delta c_t(h;u)\,dh. \tag{9}
$$

**Proof.** Set $S_*=T-\delta$. Use $u'(h)=u(\delta+h)$ for $0\le h<S_*$ and $u'(h)=u_f$ for $S_*\le h\le T'$. On the common suffix, (4) yields
$$
 G_{t+\delta}(h;u')\ge G_t(\delta+h;u),\qquad
 \mathcal X_{t+\delta}(S_*;u')\subseteq\mathcal X_t(T;u)\subseteq K_f .
$$
On the extension, (7) gives clearance at least $d_*$ and preserves terminal membership. Thus $u'$ is admissible and feasible. Its deficit on the suffix is bounded by the old deficit at the matching time, and its deficit on the extension vanishes. Integration gives (9). For an executed primary minimizer this implies
$$
 \mathcal V_{t+\delta}(T')\le\mathcal V_t(T)-\int_0^\delta c_t(h;u)\,dh .
$$
Induction gives recursive feasibility and physical noncontact on executed prefixes covering the encounter. If the initial plan has zero deficit and each replacement respects (9), the true clearance stays at least $d_*$ throughout. A strict shortfall on a continuous footprint trajectory would persist on an interval of positive length and give a positive deficit. $\square$

**Corollary (cumulative clearance deficit).** For a feasible pair $(u,\xi)$ in (8), put $B_t=\int_0^T\xi(h)\,dh$. Since $\xi\ge c_t(\cdot;u)$, the continuation in (9) admits the slack $\xi(\delta+h)$ on the common suffix and zero on the terminal extension. Thus a feasible continuation exists with
$$
 B_{t+\delta}\le B_t-\int_0^\delta\xi(h)\,dh. \tag{10}
$$
Let $a$ be the start of the encounter and $C(t)=\int_a^t[d_*-g(z(s))]_+\,ds$ the accumulated shortfall along the true trajectory. By (4) and (6), $g(z(t+h))\ge G_t(h;u)$ while the input agrees with $u$. For $0\le\tau\le\delta$, it follows that
$$
 C(t+\tau)-C(t)\le\int_0^\tau\xi(h)\,dh.
$$
Along any succession of continuations satisfying (10) with locally finite change times covering the encounter, put $\mathcal B(t+\tau)=B_t-\int_0^\tau\xi(h)\,dh$ inside each interval. Its left limit at the right endpoint is the remaining integral. For $\mathcal L=\mathcal B+C$,
$$
\begin{aligned}
 \dot{\mathcal L}(t+\tau)&=[d_*-g(z(t+\tau))]_+-\xi(\tau)\le0
             &&\text{a.e.},\\
 \mathcal L(s^+)&\le\mathcal L(s^-) &&\text{at a change time }s .
\end{aligned}\tag{11}
$$
The first inequality follows from true-state containment and the slack constraint. The second follows from (10) and continuity of $C$. Since $\mathcal B\ge0$ and $C(a)=0$, $C(t)\le B_a$ throughout the encounter. The initial budget bounds the realized clearance deficit in metre-seconds.
