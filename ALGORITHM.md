# Output-feedback collision avoidance of two rectangles during a positive-speed encounter

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position continuously within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego model includes forward rolling motion and transitions to rest. The observer identifies target motion on positive-speed arcs.

Write $e(\theta)=(\cos\theta,\sin\theta)^\top$, $J(x,y)=(-y,x)$, $R(\theta)=[e(\theta),Je(\theta)]$ and $[x]_+=\max(x,0)$. Norms are Euclidean. Time is continuous.

The ego pose in the world frame is $g_E=(p,R(\psi))\in SE(2)$. Its body motion is $\nu_E=(v,r)$, where $v=(v_x,v_y)^\top$ is the velocity in body axes and $r$ is the yaw rate. Under steering and longitudinal input $u=(\delta,b)$ the single-track dynamics determine $\nu_E$, and the kinematics recover the pose through
$$
 \dot\nu_E=f^\vartheta(\nu_E,u),\qquad \dot p=R(\psi)v,\qquad \dot\psi=r.
$$
Here $f^\vartheta$ is the nonlinear tire-force field with fixed physical parameters $\vartheta$. Admissible inputs respect the actuator constraints and yield unique trajectories in the physical domain. Any actuator state enters the joint state. At zero residual lateral tire capacity the lateral tire force is zero.

Under the neutral terminal input let $x=(v_y,r)^\top$. Below $v_0>0$ the extension uses $\dot x=-x/\tau$, and above $v_1>v_0$ it uses the rolling field. Between these speeds the rolling weight is $s^2(3-2s)$ with $s=(v_x-v_0)/(v_1-v_0)$ and the relaxation weight is its complement. Both branches give $\dot v_x=v_y r-F_d(v_x)/m$ and use the same pose kinematics. If the model admits a hold-end transition to rest, its reset preserves pose and zeros body velocity and yaw rate. A terminal handoff requires admissibility on every compatible branch, including the reset and the subsequent coast.

For the sampled ego model augment the physical state by its hold clock and held input. At a scheduled control tick apply the rest guard using the pre-tick state and incoming input, then latch the next admissible command. Use the post-jump state at the tick. Restricting a hold preserves the time to its next physical tick. Under nonpositive longitudinal command the rest state persists; admissible positive traction permits restart. The neutral terminal law keeps the ego at rest after its reset. A handoff that changes the latched input occurs on a physical tick. The continuous IMU and ISS equations hold between jumps. At a jump the joint physical and observer reset maps determine the post-jump error set and the initial radius for the next ISS estimate.

Let $p_T,V,\gamma,A,\kappa$ denote target position, speed, course, tangential acceleration and curvature. For known rear reference distance $l_T$ and constant sideslip $|\beta|<\pi/2$, $\kappa=\sin\beta/l_T$ and body heading is $\psi_T=\gamma-\beta$. The moving target obeys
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
At $t_0$ assume the ego pose $g_E^0=(p_0,R(\psi_0))$ and body motion $\nu_E^0=(v_0,r_0)$ are known. Initialize
$$
 E_{t_0}=\{(g_E^0,\nu_E^0)\},\quad z_p(t_0)=\hat p(t_0)=p_0,\quad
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
With exact ego initialization, comparison bounds $\|v-\hat v\|$ by the forced response of this scalar inequality. Together with $\|p-p_m\|\le\epsilon_p$, the heading radius and $|r-r_m|\le\epsilon_r$, this gives an enclosure $(g_E(t),\nu_E(t))\in E_t$. Denote its bounds on $\|v-\hat v\|$ and $|r-\hat r|$ by $\bar v_e(t)$ and $\bar r_e(t)$, respectively.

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
 C_s=\left\{z:\ (g_{E,z},\nu_{E,z})\in E_s,\quad y(s)-H(z,u^-)\in\mathcal N,\quad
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

For each persistent label propagate its enclosure under the applied input and intersect with an outer measurement preimage. An empty intersection excludes the label; otherwise keep its ancestry. Certificates follow the compatible trajectories inside the original domain. Extending a certificate to a newly enlarged enclosure requires separate inclusion. At a control tick with guard $G$ and rest map $R_0$, the image of a pre-tick enclosure $Z^-$ is contained in $R_0(Z^-\cap G)\cup(Z^-\setminus G)$. Use that union or an outer bound to restart continuous error propagation; the smooth-flow estimate alone does not span asynchronous guard outcomes.

## 4. Robust clearance and terminal continuation

Let $B_E$ and $B_T$ be the two rectangular footprints in their respective body frames. In ego axes they occupy $B_E$ and $\rho+QB_T$. Hence they intersect exactly when $\rho\in Z(Q)=B_E\oplus(-QB_T)$. This polygon has at most eight edges. With $h_B(n)=\max_{x\in B}n^\top x$, its support is $h_{B_E}(n)+h_{B_T}(-Q^\top n)$. The signed clearance is therefore
$$
 g(\rho,Q)=\max_{\|n\|=1}
 \big\{n^\top\rho-h_{B_E}(n)-h_{B_T}(-Q^\top n)\big\}. \tag{5}
$$
Outside $Z(Q)$, projection of $\rho$ onto the polygon gives the maximizing normal and the Euclidean distance. Inside, the smallest supporting-plane slack gives the distance to the boundary with the opposite sign. At contact $g=0$.

Write $B_i=\{x:P_i x\le k_i\}$ using the four faces of rectangle $i$. By linear programming duality, (5) equivalently maximizes $n^\top\rho-k_E^\top\lambda-k_T^\top\mu$ subject to
$$
 \|n\|=1,\qquad P_E^\top\lambda=n,\qquad P_T^\top\mu=-Q^\top n,\qquad
 \lambda,\mu\ge0 .
$$
For a common input $u$, each joint state $z$ predicts a relative pose $(\rho_z(h;u),Q_z(h;u))$. The robust gap is
$$
 G_t(h;u)=\inf_{z\in\Theta_t}g(\rho_z(h;u),Q_z(h;u)). \tag{6}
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

For a persistent label $k$, restrict the joint information set to $\Theta_{t,k}$ and form $\mathcal D_{t,k}$ from its reachable relative vertex differences. With a common input and any unit witness $n_k$, $\inf_{d\in\mathcal D_{t,k}}n_k^\top d$ lower-bounds the signed clearance of every trajectory of that label by (6a). Each label may use a different witness. Taking the best unit witness strengthens this lower bound. The directional formula still applies when the origin is inside the hull. Replacing it there by unsigned distance would discard penetration. A certified superset of the relative differences suffices for the directional infimum.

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
The observer alone supplies $v_-=\hat V-r_2$ and $k_+=|\hat\kappa|+b_\kappa$ when these satisfy the two chart inequalities. Known physical bounds may tighten them. Guard the estimated speed before evaluating the moving field or inverse, and require the validated curvature margin for the inverse. On chart exit propagate the compatible physical prior. Resume the ISS bound only with a certified initial error radius on re-entry.

Let $\hat s$ be the nominal arc length at $h$. The positive part is 1-Lipschitz, so $|s-\hat s|\le b_s=hr_2+h^2 b_A/2$, including different future stopping times. At arc coordinate $x$ the course angles differ by at most $b_\gamma+x b_\kappa$. Integrating the direction difference up to $\hat s$ and bounding the unmatched length by $b_s$ gives a displacement allowance $b_p$. The body heading allowance follows from $\psi_T=\gamma+\kappa s-\beta$ with $\gamma$ the initial course,
$$
\begin{aligned}
 b_p&=b_s+\hat s b_\gamma+\tfrac12\hat s^2 b_\kappa,\\
 b_\psi&=b_\gamma+k_+b_s+\hat s b_\kappa+b_\beta .
\end{aligned}
$$
Put $w(b)=2\sin(\min\{\pi,b\}/2)$. For a target vertex $c_j$ in body coordinates the allowance beyond initial translation is $a^T_j=b_p+\|c_j\|w(b_\psi)$. For an initially absorbed section use its position radius and heading allowance from its constant pose enclosure. A bound must cover each section present in the prior.

For the ego motion, collect $\nu_E$ and any uncertain parameters or actuator states in $y$ with $\dot y=f_y(y,u)$. Persistent parameters have zero derivative. In a fixed norm let $e_0$ enclose the initial error from the ego observer and the parameter and actuator priors. On a domain containing the predictions with incremental Lipschitz bound $L$ for $f_y$, Grönwall gives $e(h)=e_0\exp(Lh)$. A uniform Jacobian norm bound on connecting segments suffices on a smooth chart. Let $b_v,b_r$ be $e(h)$ times the operator norms of the velocity and yaw-rate projections. Then $b_\theta(h)=\int_0^h b_r(x)\,dx$ bounds the relative change in heading error from the frame origin. Integrating the difference of the two rotated velocities gives an allowance for each body vertex $e_i$,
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
Four target and four ego projections suffice given the radii. The separate block bounds can lose correlations within the ISS ellipsoid. For design clearance $d_*>0$, if an admissible input satisfies terminal inclusion and a measurable witness supplies an integrable clearance lower bound $H(h,n(h))$, then the slack $\xi(h)=[d_*-H(h,n(h))]_+$ gives
$$
 \int_0^T[d_*-G_t(h;u)]_+\,dh\ \le\ \int_0^T\xi(h)\,dh .
$$
This bound applies to a fixed input and requires an ego incremental bound valid over the forecast. Its decrease under continuation is a separate condition derived below.

On any interval $[a,b]$ use the same unit witness $n$ at both ends in the fixed prediction axes. Suppose each projected vertex difference $f_{ij}=n^\top D_{ij}$ has absolutely continuous velocity and $|\ddot f_{ij}|\le M_2$ almost everywhere, uniformly over the compatible trajectories. Each body's material-point acceleration is bounded by $\|\ddot p\|+\|c\|(|\dot r|+r^2)$, so the sum of the two body bounds suffices. With $H_a,H_b$ endpoint lower bounds for all the projected differences and $\theta=(h-a)/(b-a)$, concavity of $f_{ij}(h)-M_2h^2/2$ gives
$$
 G_t(h;u)\ge(1-\theta)H_a+\theta H_b-\tfrac{M_2}{2}(h-a)(b-h).
$$
Put $p=M_2(b-a)^2/8$ and $\delta=H_b-H_a$. Minimizing the quadratic $H_a+(\delta-4p)\theta+4p\theta^2$ gives the hold bound $\min(H_a,H_b)-p[1-|\delta|/(4p)]_+^2$ for $p>0$, and $\min(H_a,H_b)$ for $p=0$. Both endpoints use the same unit witness.

For a labeled smooth piece carry $\xi_{kj}(\theta)=[d_*-H_{kj}(\theta)]_+$ using this quadratic. Integrate each label and their pointwise maximum over the hold by splitting at the real zeros and pairwise crossings of the deficit quadratics. The integrated envelope cannot exceed the area computed with the maximum deficit across that same hold. Restriction integrates the original polynomials on the retained absolute time interval. If admission also requires $H_{kj}\ge d_{\min}>0$ throughout every piece with $d_{\min}\le d_*$, the same physical floor holds under restriction, validated replacement and the zero-slack terminal continuation. Endpoint errors must cover numerical trajectory error as well as physical uncertainty.

For the uniform remainder $p$, let $d_r$ be the finite list of nominal endpoint vertex differences and $e_r$ their isotropic error radii enlarged by $p$. The best signed lower bound for this hold is $\gamma=\max_{\|n\|=1}\min_r(n^\top d_r-e_r)$. For a fixed control sequence the least possible slack is $[d_*-\gamma]_+$. Merging identical rows leaves a lower envelope of sinusoids on the circle. Its maximum occurs at a stationary point of a nonconstant row, a crossing of distinct rows, or on a constant envelope. A single arbitrary direction covers the case with no crossings and no active nonconstant row. This elimination retains the unit-direction dual also for overlap. The tighter quadratic bound has its own direction dependence. Intersample interpolation permits jumps in acceleration with continuous velocity and requires separate pieces across velocity resets.

For a held input and direction-independent endpoint error radii, collect the projected rows of one label as $n^\top d_p-c_p$, where $c_p$ includes the endpoint radius and chord reserve. The best common signed lower bound on that hold is $\max_{\|n\|=1}\min_p(n^\top d_p-c_p)$. This signed lower bound applies also through overlap. The least nonnegative stage slack is the positive part of the design clearance minus this bound.


For design clearance $d_*>0$, choose the realizable constant terminal input $u_f=(0,b_f)$, $|b_f|<1$. Let $\mathcal A_f$ contain states admitting the handoff to $u_f$ and an admissible forward flow under it. With $g(z)$ denoting (5) at the relative pose of $z$, define
$$
 K_f=\{z\in\mathcal A_f:\ g(\Phi_h^{u_f}(z))\ge d_*\quad\forall h\ge0\}. \tag{7}
$$
For $z\in K_f$ and $s,h\ge0$, the suffix remains admissible and $g(\Phi_h^{u_f}(\Phi_s^{u_f}(z)))=g(\Phi_{s+h}^{u_f}(z))\ge d_*$. Hence $\Phi_s^{u_f}(K_f)\subseteq K_f$. Every nonempty information set contained in $K_f$ has this common continuation.

**Terminal dissipation under neutral input.** Put $x=(v_y,r)^\top$, $D=\operatorname{diag}(m,I_z)$, $d=\sqrt{I_z/m}$ and $y=\sqrt{x^\top D x/m}$. Then $E=my^2/2$ is the lateral and yaw kinetic energy. With $u_f=0$, the wheel lateral velocities are $w_i=b_i^\top x$ with $b_{\rm front}=(1,l_f)^\top$ and $b_{\rm rear}=(1,-l_r)^\top$. Multiplying the two Fiala equations by $v_y$ and $r$ gives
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
It suffices to check $A(0),A(V_+)\succeq\lambda D$ for some $\lambda>0$, since $A$ is affine in $v$. The endpoint $v=0$ only evaluates the affine matrix bound. They give $\dot E\le-2\lambda E$ wherever the rolling field applies. In the declared low-speed extension neutral input gives $\dot x=-x/\tau$. When $\lambda\le1/\tau$, the same inequality holds for that field and its convex blend with the rolling field because $\dot E$ is linear in $\dot x$. The extension is a separate physical modeling choice. A parameter family requires the inequalities uniformly for its members.

The speed region itself admits a finite invariance test. Across the neutral fields $\dot v_x=-b(v_x)+v_y r$, where $b=F_d/m$. Bound $0\le b(v)\le\ell v$ on $[0,V_+]$ with $\ell<2\lambda$. Since $|v_y r|\le c y^2$, $c=1/(2d)$, define
$$
 S=v_x+\frac{cy^2}{2\lambda},\qquad Q=v_x-\frac{cy^2}{2\lambda-\ell}.
$$
Substitution gives $\dot S\le0$, $\dot Q\ge-\ell Q$ and $y(h)\le y(0)e^{-\lambda h}$. Thus $S\le V_+$, $Q>0$, $y\le Y$ keep the rolling motion in the region up to any reset, after which the neutral footprint is stationary. A sideslip bound $|v_y|\le k v_x$ is preserved by $y\le kQ$ if $\lambda\ge\ell$. Other actuator and physical limits must admit this continuation. If the physical model ends at a positive speed floor, the infinite continuation requires an admissible model below it.

**Separation without forecasting the limiting heading.** Work with a continuous lift of $\psi_E$. Since $|r|\le y/d$, the interval
$$
 I=[\psi_E-\Gamma,\psi_E+\Gamma],\qquad \Gamma=y/(d\lambda)
$$
is nested along the coast since $|\dot\psi_E|\le-\dot\Gamma$ almost everywhere. Its limit is the single heading $\Psi_\infty=\psi_E+\int_0^\infty r(s)\,ds$, with $\Psi_\infty(\Phi_h^{u_f}(z))=\Psi_\infty(z)$ by additivity of the yaw integral. Take $\Gamma<\pi/2$. For any $\phi\in I$ and $n=\pm Je(\phi)$, the instantaneous projected speed of an ego material point $p$ satisfies
$$
 |n^\top\dot p|\le V_+\Gamma+|v_y|+a|r|\le K y,
 \qquad W=K y/\lambda ,
$$
where $a$ is the largest vertex radius and $K=V_+/(d\lambda)+\sqrt{1+a^2/d^2}$. Here $V_+\Gamma$ bounds the longitudinal projection and Cauchy--Schwarz gives the second term of $K$. Since $-\dot W\ge Ky$, the loss of projected clearance over $[0,h]$ is at most $W(0)-W(h)$ for every fixed $\phi\in I(h)$, since nesting makes the speed bound valid throughout.

Write $u_E(n)$ for the current upper ego footprint projection. Let $I_T=[l_T',u_T']$ be the interval of all future target projections on a fixed unit $n$. For a stopped target it is the footprint projection. For a straight moving target add the projected remaining path segment or ray to that projection. Its remaining length is $V^2/(-2A)$ for $A<0$ and unbounded otherwise. For $\kappa\ne0$ each vertex $c_j$ follows
$$
 x_j(s)=O+R(\psi_T+\kappa s)\big(c_j-Je(\beta)/\kappa\big),
 \qquad O=p_T+Je(\gamma)/\kappa .
$$
On a finite arc the extremes of $n^\top x_j$ occur at endpoints or at alignment of the rotating radius with $\pm n$. On a full turn they are $n^\top O\pm\|c_j-Je(\beta)/\kappa\|$. Taking the extrema over four vertices gives $I_T$, which shrinks by restriction of the future.

For any unit $n$ let $q_z(n)=l_T'(n)-u_E(n)$, the lower endpoint of the future target projection minus the upper endpoint of the current ego projection. Write $n_\pm=Je(\psi_E\pm\Gamma)$. The terminal condition is
$$
 F(z)=\max_{\sigma\in\{-1,1\}}
       \min_{j\in\{-,+\}}q_z(\sigma n_j)-W-d_*\ge0 .
$$
Only the two endpoint directions are needed for each common sign. Every intervening unit normal is a nonnegative combination of the endpoint normals with coefficient sum at least one. Hence a positive lower bound on both endpoint projections of every relative material-point difference holds throughout the sector. For $\Gamma=0$ the two normals coincide.

To prove invariance, keep a sign witnessing $F(z(0))\ge0$. Each endpoint of $I(h)$ belonged to the original sector. Along that fixed direction the target's remaining projection can only shrink, and the ego advances by at most $W(0)-W(h)$. Therefore $F(z(h))\ge F(z(0))$. This proves terminal membership on the invariant speed region. Strict inequalities give interior, for instance for a braking target sufficiently far to one side of a nearly straight ego vehicle. The finite-arc extrema vary continuously there. Information sets must fit within the certified domain, and reachability from a particular encounter remains a separate feasibility condition.

On the pure neutral relaxation branch, yaw accrued up to a rest reset at time $s$ is $\tau r(1-e^{-s/\tau})$. If the coast never resets, the limiting heading is $\psi_E+\tau r$ with projection allowance $\tau|v_y|+\tau(V_+\tau+a)|r|$. Use the sector bound for uncertain reset times.

**Rest handoff.** The neutral input preserves the pose of any terminal state with $v_x=v_y=r=0$. For a subset $Z_0$ of such states, any unit $n$ with $\inf_{z\in Z_0}q_z(n)\ge d_*$ certifies the full continuation. Its future target sweep shrinks under restriction. For a straight target, if $n^\top e(\gamma)\ge0$ for every compatible course, every possible future translation has nonnegative projection and the initial gap suffices. The union of rolling and resting entry tests admits mixed labels by partitioning their terminal states, with one admissible neutral command for all subsets.

A fresh rolling handoff may use an inner test $\widehat K_f(q_0)\subseteq K_f$ requiring a uniform entry margin $Q\ge q_0>0$. Under straight neutral coast with $F_d/m=\ell v_x$ one has $Q(s)=Q(0)e^{-\ell s}$ up to reset. The fixed margin can be lost immediately starting at $q_0$. What persists is the admissible safe tail from the certified handoff in $K_f$. The all-time sweep in its projection test must cover the entire target label: for an unbounded arc initially directed along the positive longitudinal axis, the minimum longitudinal displacement is $-1/\kappa$ for $\kappa>0$. A uniform finite lower bound may therefore fail as $\kappa\downarrow0$ despite a forward straight ray at zero curvature.

## 5. Predictive barrier

For a horizon $T>0$, let $\mathcal U_t(T)$ consist of common inputs admissible for every $z\in\Theta_t$ such that
$$
 \mathcal X_t(T;u)\subseteq K_f .
$$
The single clearance condition is $G_t(h;u)+\xi(h)\ge d_*$, with $\xi(h)\ge0$. A zero deficit certifies the design clearance. A positive deficit can include contact or overlap.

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
The equality follows by taking $\xi=c_t$ for each input. An empty family has value $+\infty$. The primary criterion uses the accumulated safety deficit in the predictive-barrier construction of Huang, Wang, Margellos and Goulart. [Predictive Control Barrier Functions](https://arxiv.org/abs/2502.08400)

When the primary minimum is attained, choose among its minimizers the input minimizing $\int_0^T(u-\bar u_t)^\top W(u-\bar u_t)\,dh$, where $W\succ0$ and $\bar u_t$ is the nominal path-following CLF command forecast. This tie-break preserves the minimum deficit.

## 6. The primary value as a control barrier function

Write $V(\Theta_t,T)=\mathcal V_t(T)$ for (8). For a fixed horizon the barrier is a function of the joint information state. We use the nonnegative deficit convention. The trajectory-wise CBF condition requires that a common admissible input keeps the value nonincreasing for every compatible observation and preserves the design clearance from the zero level.

**Main theorem.** Under the stated model and error bounds, assume (4) holds from a prior containing the true state, admissible inputs are closed under restriction and the terminal continuation (7), and (8) attains its minimum on the feasible domain. Then $V(\cdot,T)$ is a control barrier function on the joint information state.

**Proof.** Take any feasible $u$, any prefix $0<\delta\le T$ and any compatible observation on that prefix. Set $S_*=T-\delta$. For any $T'>0$ with $T'\ge S_*$, use $u'(h)=u(\delta+h)$ for $0\le h<S_*$ and $u'(h)=u_f$ for $S_*\le h\le T'$. On the common suffix, (4) yields
$$
 G_{t+\delta}(h;u')\ge G_t(\delta+h;u),\qquad
 \mathcal X_{t+\delta}(S_*;u')\subseteq\mathcal X_t(T;u)\subseteq K_f .
$$
On the extension, (7) gives clearance at least $d_*$ and preserves terminal membership. Thus $u'$ is admissible and feasible. Integration of the suffix bound and the zero terminal deficit gives
$$
 V(\Theta_{t+\delta},T')\le D_{t+\delta}(u')
 \le D_t(u)-\int_0^\delta c_t(h;u)\,dh .
$$
This proves recursive feasibility for any feasible prefix. For a primary minimizer $u^\star$, $D_t(u^\star)=V(\Theta_t,T)$, whence
$$
 V(\Theta_{t+\delta},T')+\int_0^\delta c_t(h;u^\star)\,dh
 \le V(\Theta_t,T). \tag{9}
$$
Take $T'=T$ and write $\mathcal S_T=\{\Theta:V(\Theta,T)=0\}$. At value zero, nonnegativity forces every successor value to be zero. A strict clearance shortfall on any compatible continuous footprint trajectory would persist on a time interval and give a positive integral. Conversely, a feasible common plan maintaining the design clearance has zero deficit. Thus $\mathcal S_T$ consists exactly of the information states admitting such a plan to the terminal set. $\square$

For fixed $T$, (9) also gives the upper right derivative *along each compatible information trajectory* driven by $u^\star$,
$$
 \limsup_{\delta\downarrow0}\frac{V(\Theta_{t+\delta},T)-V(\Theta_t,T)}{\delta}
 \le -c_t(0;u^\star).
$$
Indeed $c_t(h;u^\star)$ is a supremum of continuous individual clearance deficits and is lower semicontinuous in $h$. This is a trajectory-wise CBF statement. Continuity of $V$ with respect to the information set or a classical state-gradient CBF condition would require additional regularity.

**Lemma (closure of certified plans under restriction).** Represent a plan by $\Pi_t=(((I_j,u_j,\mathcal C_j))_{j=0}^{m-1},u_f,\mathcal C_f)$. Its active intervals have total duration $H\le T$. Each certificate covers physical admissibility and the per-label deficit over its entire interval. The terminal certificate covers the actual common handoff and safe admissible continuation for every compatible state indefinitely. Complete the plan through $T$ with this tail and zero slack. The update family contains fresh certified plans and restriction of the previously accepted plan to the surviving trajectories. After executing $\delta$, delete elapsed intervals and restrict the first remaining interval in its original clock and coordinates. By (4) the old bounds apply on each remaining domain. If $\delta<H$, the terminal handoff remains at the same absolute time; if $\delta\ge H$, only the safe suffix of the terminal law remains. The successor active duration is $(H-\delta)_+$, including zero. Along a common observation history, $\mathcal R_{s_2}(\mathcal R_{s_1}(\Pi_t))=\mathcal R_{s_1+s_2}(\Pi_t)$ because both restrictions intersect the same physical trajectory and time domain with the same suffix. This constructs a feasible successor in this family even when a tighter fresh handoff margin or intersample test excludes the same trajectory on a new grid.

**Corollary (cumulative clearance deficit).** For a feasible pair $(u,\xi)$ in (8), put $B_t=\int_0^T\xi(h)\,dh$. Since $\xi\ge c_t(\cdot;u)$, the feasible continuation in the proof admits the slack $\xi(\delta+h)$ on the common suffix and zero on the terminal extension. Thus a feasible continuation exists with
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

For every accepted feasible pair, $V(\Theta_t,T)\le D_t(u)\le B_t$. The budget corollary applies at the actual switch time, using the prefix actually applied. Restriction of $\Pi_t$ supplies the backup whenever the admitted certificates are sound, the physical input is executed as certified and conditioning follows (4). The cap gives $B_{t+\delta}+C(t+\delta)-C(t)\le B_t$. If $B_a=0$, continuity of the footprints gives $g(z(t))\ge d_*$ throughout the encounter, since any strict shortfall would contribute positive integral on an interval.

**Conditioning a common budget on surviving admission labels.** Index a finite cover of the admission prior by persistent labels $k$. A label denotes the physical hypotheses it contains. Each observation restricts those hypotheses along the applied input history. Discard a label only when its compatible subset is empty. Let $I$ be the labels currently retained, and let $\xi_k(h)\ge 0$ upper-bound the clearance deficit of every trajectory in label $k$ under the accepted common plan. Write $Q_k$ for the accumulated upper bound on that label's executed deficit, initially zero. The common future budget is $B=\int_0^T\max_{k\in I}\xi_k(h)\,dh$. Using a common future slack preserves the order of maximization and integration in (8).

After executing a prefix of length $\delta$, let $J\subseteq I$ be the nonempty set of surviving labels. Update $Q'_j=Q_j+\int_0^\delta\xi_j(h)\,dh$ for $j\in J$. On the identical suffix, the old bounds for these labels still apply by (4). Terminal membership and admissible continuation supply zero slack on the extension. Thus the shifted plan provides the following cap on the common future budget of a replacement plan:
$$
 B'\le\int_\delta^T\max_{j\in J}\xi_j(h)\,dh .
$$
This is an existence statement for the shifted certificate under the theorem's hypotheses. A numerical re-evaluation must either justify inheritance on its represented sets or validate the replacement within the cap. Since $\max_{j\in J}Q'_j\le\max_{k\in I}Q_k+\int_0^\delta\max_{k\in I}\xi_k(h)\,dh$, the computable upper bound $\max_{k\in I}Q_k+B$ is nonincreasing across accepted updates and bounds $C(t)$ by retention of the true label. The same inequality holds with the original common suffix cap from (10), since the past increment is bounded by the original common prefix integral. This permits use of that cap when only the looser continuation has been validated. The previous corollary applies between updates. A change of design clearance defines a new deficit functional and starts a new accounting interval.

**Pairing history and forecast on an accepted plan.** Put $B_k=\int_0^T\xi_k(h)\,dh$. The three bounds satisfy
$$
 L_t=\max_{k\in I}(Q_k+B_k)
 \le\max_{k\in I}Q_k+\max_{k\in I}B_k
 \le\max_{k\in I}Q_k+B .
$$
The first inequality separates two maxima. The second moves the maximum inside the integral. A label that covers several physical trajectories can still switch its worst member in time.

For the identical physical suffix and every surviving label $j$, (4) restricts the domain at each absolute prediction time. Thus $\xi_j(\delta+h)$ remains valid through $T-\delta$ and may be replaced by its pointwise minimum with any valid new slack there. Append zero slack under (7). Then $B'_{j,\mathrm{shift}}\le B_j-\int_0^\delta\xi_j(h)\,dh$, so $Q'_j+B'_{j,\mathrm{shift}}\le Q_j+B_j$. This proves existence of a witness satisfying both the common suffix cap and $L'\le L_t$ under the original restrictions on the flow, inputs and terminal handoff. Every replacement plan must satisfy (10) and the paired cap independently. A validated tighter common cap may also be used. Along accepted plans $C(t)\le L_t\le L_a$ since the true label's past bounds the executed deficit. Within a prefix the amount transferred from each $B_k$ to $Q_k$ cancels exactly. This bound uses the same physical label through each change of plan. It holds on an accounting interval with fixed clearance. The primary objective (8) is unchanged, but the accepted feasible family may be smaller. Equation (9) for the original optimal value requires its original minimizer. A numerical controller must establish inclusion on its represented domains before inheriting slack and validate a realizable extension.

**Corollary (admission with a positive budget).** Suppose $g(z(a))\ge d_*$ and $g$ along every compatible physical trajectory has a common Lipschitz constant $L_g>0$ through the encounter. Take $B_{\rm adm}=B_a$, tightened to $\min(B_a,L_a)$ when both caps hold. The function $c(t)=[d_*-g(z(t))]_+$ is $L_g$-Lipschitz with $c(a)=0$, so $c(t)/L_g\le t-a$. Integrate $c(t-s)\ge c(t)-L_gs$ on $0\le s\le c(t)/L_g$ to get $c(t)^2/(2L_g)\le C(t)\le B_{\rm adm}$. Hence $g(z(t))\ge d_*-\sqrt{2L_g B_{\rm adm}}$. For $0<d_{\min}\le d_*$ the cap $B_{\rm adm}\le(d_*-d_{\min})^2/(2L_g)$ suffices. Strict positivity follows from $2L_g B_{\rm adm}<d_*^2$. Each unit projection of a relative vertex pair has speed bounded by the two center-speed bounds plus the two products of maximum vertex radius and absolute yaw-rate bound. Finite minima and the maximum over unit directions preserve that Lipschitz constant. Footprints are continuous at a velocity reset. The speed and rate bounds must hold over the interval claimed. If $L_g=0$, clearance is constant.
