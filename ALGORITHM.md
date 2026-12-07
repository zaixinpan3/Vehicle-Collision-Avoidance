# Output-feedback collision avoidance of two rectangles during a positive-speed encounter

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position continuously within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego prediction uses the forward-rolling domain $v_x>0$. The observer identifies target motion on positive-speed arcs.

Write $e(\theta)=(\cos\theta,\sin\theta)^\top$, $J(x,y)=(-y,x)$, $R(\theta)=[e(\theta),Je(\theta)]$ and $[x]_+=\max(x,0)$. Norms are Euclidean. Time is continuous.

The ego pose in the world frame is $g_E=(p,R(\psi))\in SE(2)$. Its body motion is $\nu_E=(v,r)$, where $v=(v_x,v_y)^\top$ is the velocity in body axes and $r$ is the yaw rate. Under steering and longitudinal input $u=(\delta,b)$ the single-track dynamics determine $\nu_E$, and the kinematics recover the pose through
$$
 \dot\nu_E=f^\vartheta(\nu_E,u),\qquad \dot p=R(\psi)v,\qquad \dot\psi=r.
$$
Here $f^\vartheta$ is the nonlinear tire-force field with fixed physical parameters $\vartheta$. Admissible inputs respect the actuator constraints and yield unique trajectories in the physical domain. Any actuator state enters the joint state. At zero residual lateral tire capacity the lateral tire force is zero.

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

## 2. Invariant–covariant observation and joint uncertainty

The observer restricts the joint physical states on which the controller evaluates clearance.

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

### Invariant ego observer

The extended pose $(R,w,p)\in SE_2(2)$ has rotation $R=R(\psi)$ and inertial velocity $w=Rv$. Its matrix representation, with the two translational columns in inertial axes, is
$$
 \mathcal X_E=\begin{bmatrix}R&w&p\\0_{1\times2}&1&0\\0_{1\times2}&0&1\end{bmatrix}.
$$
The IMU measures body-frame inertial acceleration $a=\dot v+rJv$. Thus $\dot R=RrJ$, $\dot w=Ra$ and $\dot p=w$ also during combined steering and braking. Write $p_m,a_m,r_m,\rho_m$ for the compensated readings and $\epsilon_p,\epsilon_a,\epsilon_r,\epsilon_\rho$ for their residual bounds. Initialize from the known ego state. For $\alpha>0$ form
$$
\begin{aligned}
\dot p_1&=\alpha(p_m-p_1),&\dot p_2&=\alpha(p_1-p_2),&
g&=\alpha^2(p_m-2p_1+p_2),\\
\nabla_{r_m} b_1&=\alpha(a_m-b_1),&\nabla_{r_m} b_2&=\alpha(b_1-b_2),& b&=b_2 .
\end{aligned}
$$
Take $p_i(0)=p(0)-iw(0)/\alpha$ and $b_i(0)=0$. With exact readings the initial conditions give $g(0)=\dot g(0)=0$. Both $g$ and $Rb$ solve $(D+\alpha)^2 z=\alpha^2 Ra$ with those data, so $g=Rb$.

Let $d_p=\hat R^\top(p_m-\hat p)$, $d_\psi=\det[b,\hat R^\top g]/(\|b\|^2+\sigma^2)$, $r_o=r_m+k_\psi d_\psi$ and $\sigma,k_\psi,k_w,k_p>0$. Use
$$
 \dot{\hat R}=\hat R r_oJ,\qquad \dot{\hat w}=\hat R(a_m+k_w d_p),\qquad
 \dot{\hat p}=\hat w+k_p\hat R d_p,\qquad \hat v=\hat R^\top\hat w,\quad\hat r=r_m .
$$
Translations cancel in $d_p,g$ and a common inertial rotation rotates $g,\hat R$ together. With $Q=\hat R^\top R=R(\theta)$ and $q_b=\|b\|^2/(\|b\|^2+\sigma^2)$ the nominal error obeys $\dot\theta=-k_\psi q_b\sin\theta$. Thus $\tan(\theta/2)$ decays by the factor $\exp(-k_\psi\int q_b)$, except at the antipode. A uniform positive lower bound on the integral of $q_b$ over consecutive windows gives local exponential convergence. Constant straight speed supplies no acceleration excitation.

For residual inputs let $B_0=\epsilon_a$, $\dot B_i=-\alpha B_i+\alpha B_{i-1}+\epsilon_r\|b_i\|$, $B_i(0)=0$ for $i=1,2$. Rotating each measured filter into true inertial axes and subtracting its ideal counterpart proves the comparison. The GNSS feedthrough and the two stable GNSS filters contribute at most $4\alpha^2\epsilon_p$. Consequently $|d_\psi-q_b\sin\theta|\le D_\psi=\|b\|(4\alpha^2\epsilon_p+B_2)/(\|b\|^2+\sigma^2)$. Integrate
$$
 \dot{\bar\theta}=-k_\psi q_b\sin\bar\theta+\epsilon_r+k_\psi D_\psi
$$
from the prior radius, making $\pi$ absorbing. A gyro-only arc may be intersected after recentering about $\hat\psi$.

In the left-invariant error coordinates $e_T=(\hat R^\top(p-\hat p),\hat R^\top(w-\hat w))$, the homogeneous matrix is $F\otimes I_2-I_2\otimes r_o J$ with $F=\left[\begin{smallmatrix}-k_p&1\\-k_w&0\end{smallmatrix}\right]$. The forcing is $-k\otimes\hat R^\top n_p+(0,Qa-a_m)$ with $k=(k_p,k_w)^\top$. Choose $P\succ0$ and $\lambda_E>0$ with $F^\top P+PF\preceq-2\lambda_E P$. The skew term drops out of the derivative of $\|e_T\|_{P\otimes I_2}^2$. Cauchy--Schwarz and $Qa-a_m=Q(a-a_m)+(Q-I)a_m$ give the radius
$$
 \dot U_E=-\lambda_E U_E+\sqrt{k^\top Pk}\epsilon_p+
 \sqrt{P_{22}}\big(\epsilon_a+2\|a_m\|\sin(\bar\theta/2)\big).
$$
Initialize $U_E$ above the prior metric error. The position and inertial velocity radii are $u_j=U_E\sqrt{(P^{-1})_{jj}}$, $j=1,2$. The ego set $E_t$ uses $\bar v_e=u_2+2\|\hat v\|\sin(\bar\theta/2)$ and $\bar r_e=\epsilon_r$.

### Covariant target flow and analytical KKL coordinates

Carry the signed speed $\nu$, unit course $d$ in ego axes, and persistent $A,\kappa$. Set $V=[\nu]_+$, $\dot\nu=A$, $\nabla_r d=\kappa VJd$ and $\nabla_r\rho=Vd-v$. A braking trajectory continues to negative latent speed with zero physical velocity. An initially stationary member can take $\nu=A=0$ with all admissible headings. The forward model excludes launch from a nonpositive latent speed with $A>0$.

In frozen axes define $s_-(\tau)=\int_0^\tau[\nu-Au]_+du$ and $h_-(\tau)=\rho-s_-\operatorname{sinc}(\kappa s_-/2)R(-\kappa s_-/2)d$. For each $\lambda_i=\omega/i$, $i=1,2,3$, set
$$
 T_i=\lambda_i\int_0^\infty e^{-\lambda_i\tau}h_-(\tau)\,d\tau .
$$
The polynomial growth bound on $s_-$ gives absolute convergence. Translating the virtual history translates each $T_i$ by the same amount. Rotating the history rotates the three vectors. Shifting the integration origin along the extended flow and differentiating gives $D T_i F_0=\lambda_i(\rho-T_i)$ in frozen axes, with the same along-flow identity through absorption. The virtual backward extension also covers times before admission. Equivariance restores the ego translation and rotation:
$$
 \nabla_r T_i=-\lambda_i T_i+\lambda_i\rho-v,\qquad
 \nabla_{\hat r}\hat Z_i=-\lambda_i\hat Z_i+\lambda_i\rho_m-\hat v .
$$
For $e_i=T_i-\hat Z_i$ subtraction yields $\dot e_i=-(\lambda_i I+rJ)e_i+(\hat v-v)+(\hat r-r)J\hat Z_i-\lambda_i n_\rho$. In the ideal cascade $\|e_i(t)\|=e^{-\lambda_i(t-a)}\|e_i(a)\|$. In the disturbed cascade the common rotation makes zero contribution to the norm derivative. With $\hat Z_i(a)=\rho_m(a)$ the comparison filters
$$
\begin{aligned}
 U_i(a)&=\epsilon_\rho+V_+/\lambda_i+A_+/\lambda_i^2,\\
 \dot U_i&=-\lambda_i U_i+\bar v_e+\bar r_e\|\hat Z_i\|+\lambda_i\epsilon_\rho
\end{aligned}
$$
bound $\|e_i\|$. The initial bound follows by integrating $s_-\le V_+\tau+A_+\tau^2/2$. Each radius is its exponentially decaying initial value plus the exponential convolution of its forcing.

### Moving-chart reconstruction and physical uncertainty

Write $X=(\rho,w_C,f_C)$ with $w_C=Vd$ and $f_C=Ad+\kappa V^2Jd$ on a moving arc. At an absorbed state $w_C=f_C=0$. On a compact chart $0<v_-\le\|w_C\|\le V_+$ the maps $d=w_C/\|w_C\|$, $A=d^\top f_C$ and $\kappa=(Jd)^\top f_C/\|w_C\|^2$ are Lipschitz in a fixed block norm with specified physical scales. A common backward interval stays moving. On this interval Taylor expansion through acceleration has an incremental remainder bounded by $L\tau^3\|X-Y\|$ since the jerk along the explicit flow is Lipschitz there. On the tail, $|s_{-,X}-s_{-,Y}|\le\tau|\Delta V|+\tau^2|\Delta A|/2$. The chord difference is bounded by this term plus $s_{\max}\|\Delta d\|+s_{\max}^2|\Delta\kappa|/2$. Its exponential integral over the tail decays faster than any inverse power of the pole. Hence
$$
 T_i=\rho-w_C/\lambda_i+f_C/\lambda_i^2+\mathcal R_i,\qquad
 \operatorname{Lip}(\mathcal R_i)=O(\lambda_i^{-3}).
$$
Let $H_{i,:}=(1,-i,i^2)$ and $Q_\omega=(\operatorname{diag}(1,\omega,\omega^2)H^{-1})\otimes I_2$. Then $Q_\omega T=I+\Delta_\omega$ as a map on $X$, with $\operatorname{Lip}(\Delta_\omega)=O(1/\omega)$. A verified upper bound $L<1$ gives a lower Lipschitz constant $1-L$ for the preconditioned map. This statement requires a positive moving-speed floor. At rest an entire family of headings has the same stationary output.

On the moving chart $Q_\omega\hat Z$ initializes the minimization of $\|Q_\omega(T(X)-\hat Z)\|_*$. For fixed $(\nu,A,\kappa)$ write $T_i=\rho+M_i d$, $M_i=a_i I+b_i J$. With $Y=Q_\omega\hat Z$ and preconditioned coefficients $N_j$, eliminate $\rho=Y_1-N_1d$. The remaining cost is a constant minus $2d^\top c$, $c=\sum_{j=2,3}\chi_j^2 N_j^\top Y_j$ for block weights $\chi_j$. Choose $d=c/\|c\|$ when $c\ne0$; every unit direction minimizes the cost at $c=0$. Three real nonlinear parameters remain. For a global minimizer and a certified $L<1$, the physical error is bounded by $2\sup_{\|e_i\|\le U_i}\|Q_\omega e\|_* /(1-L)$. For any approximate point in the chart the numerator can instead use the measured fit residual plus the error support and a certified map-evaluation defect.

For safety use the full preimage $\mathcal K_t=\{\xi\in\mathcal K_{\rm adm}:\|T_i(\xi)-\hat Z_i\|\le U_i,\ i=1,2,3\}$. This includes every indistinguishable stopped heading and all compatible signed clocks. Any outer enclosure of its physical image gives valid radii about the actual nominal decoder. High bandwidth multiplies velocity and acceleration noise by factors of order $\omega$ and $\omega^2$ in the preconditioner.

## 3. From ISS to a joint prediction

Let $z$ denote a joint physical state and $\Phi_h^u(z)$ its flow under a common admissible input. It carries the same persistent parameters through the encounter. At time $s$, let $C_s$ contain the states consistent with the current output and observer bounds. With $H$ the bias-inclusive sensor map above, the joint restriction on the extended state is
$$
 C_s=\left\{z:\ (g_{E,z},\nu_{E,z})\in E_s,\quad y(s)-H(z,u^-)\in\mathcal N,\quad
 \|T_i(\xi_z)-\hat Z_i(s)\|\le U_i(s),\ i=1,2,3\right\}. \tag{3}
$$
Here $u^-$ denotes the applied input that generated the observation. The latent clock is propagated through an absorbing stop.

Starting from a joint prior containing the truth, propagate under the applied input and restrict by $C_s$ as measurements arrive continuously. In particular, for a prefix $u$ of duration $\delta$ this evolution is
$$
 \Theta_{t+\delta}=\left\{\Phi^u_\delta(z):z\in\Theta_t,\quad
 \Phi^u_s(z)\in C_{t+s}\ \text{for all }s\in(0,\delta]\right\}.
$$
The true state satisfies each restriction. Let $\mathcal X_t(h;u)=\Phi^u_h(\Theta_t)$ and $u_{\rm tail}(s)=u(\delta+s)$. Composition of flows gives
$$
 \Theta_{t+\delta}\subseteq\mathcal X_t(\delta;u),\qquad
 \mathcal X_{t+\delta}(h;u_{\rm tail})\subseteq\mathcal X_t(\delta+h;u),
 \quad h\ge0 \text{ on the common continuation}. \tag{4}
$$
The ISS bound establishes containment of the true extended target in (3). Restriction of the propagated joint set establishes (4). A pair of true-state enclosures with different centers need not be nested.

## 4. Robust clearance and terminal continuation

Let $B_E$ and $B_T$ be the two rectangular footprints in their respective body frames. In ego axes they occupy $B_E$ and $\rho+QB_T$. Hence they intersect exactly when $\rho\in Z(Q)=B_E\oplus(-QB_T)$. This polygon has at most eight edges. With $h_B(n)=\max_{x\in B}n^\top x$, its support is $h_{B_E}(n)+h_{B_T}(-Q^\top n)$. The signed clearance is therefore
$$
 g(\rho,Q)=\max_{\|n\|=1}
 \big\{n^\top\rho-h_{B_E}(n)-h_{B_T}(-Q^\top n)\big\}. \tag{5}
$$
Outside $Z(Q)$, projection of $\rho$ onto the polygon gives the maximizing normal and the Euclidean distance. Inside, the smallest supporting-plane slack gives the distance to the boundary with the opposite sign. At contact $g=0$.

For a common input $u$, each joint state $z$ predicts a relative pose $(\rho_z(h;u),Q_z(h;u))$. The robust gap is
$$
 G_t(h;u)=\inf_{z\in\Theta_t}g(\rho_z(h;u),Q_z(h;u)). \tag{6}
$$

For a relative footprint $Z=B_T^{\rm pose}\oplus(-B_E^{\rm pose})$, (5) reads $g=\max_{\|n\|=1}\inf_{d\in Z}n^\top d$. Any unit direction thus gives a lower bound. The same input acts on all compatible states.

**From observer error to clearance.** Express each motion in axes fixed at its own initial ego pose. In these coordinates the initial ego pose is the origin with heading zero, and the target starts at $\rho$. Common translation and yaw cancel exactly. A unit direction in these axes provides a valid geometric witness in each hypothesis.

Write the NRMM blocks as $(\rho,q,f)$, with $f$ the initial target inertial acceleration in these axes. For each block $j$, take $r_j\ge\sup_{\xi\in\mathcal K_t}\|X_j(\xi)-\hat X_j\|$. On a moving initial section let $V,\hat V\ge v_->0$ and $|\kappa|,|\hat\kappa|\le k_+<1/l_T$. For $d=q/V$, both $A=d^\top f$ and $N=(Jd)^\top f$ have error at most $b_A$ below. The identity $\|q-\hat q\|^2=(V-\hat V)^2+V\hat V\|d-\hat d\|^2$ bounds the chord and angle errors by $b_d$ and $b_\gamma$. Applying the mean value theorem to $\kappa=N/V^2$ and $\beta=\arcsin(l_T\kappa)$ gives
$$
\begin{aligned}
 b_d&=\min(2,r_2/v_-),\quad b_\gamma=2\arcsin(b_d/2),\\
 b_A&=r_3+\|\hat f\|b_d,\\
 b_\kappa&=b_A/v_-^2+2\|\hat f\|r_2/v_-^3,\\
 b_\beta&=l_T b_\kappa/\sqrt{1-(l_T k_+)^2}.
\end{aligned}
$$
The observer alone supplies $v_-=\hat V-r_2$ and $k_+=|\hat\kappa|+b_\kappa$ when these satisfy the two chart inequalities. Known physical bounds may tighten them. The ISS estimate applies on each moving arc with an initial radius enclosing all compatible states. Outside this chart the physical prior and the measurement bounds define the admissible states.

Let $\hat s$ be the nominal arc length at $h$. The positive part is 1-Lipschitz, so $|s-\hat s|\le b_s=hr_2+h^2 b_A/2$, including different future stopping times. At arc coordinate $x$ the course angles differ by at most $b_\gamma+x b_\kappa$. Integrating the direction difference up to $\hat s$ and bounding the unmatched length by $b_s$ gives a displacement allowance $b_p$. The body heading allowance follows from $\psi_T=\gamma+\kappa s-\beta$ with $\gamma$ the initial course,
$$
\begin{aligned}
 b_p&=b_s+\hat s b_\gamma+\tfrac12\hat s^2 b_\kappa,\\
 b_\psi&=b_\gamma+k_+b_s+\hat s b_\kappa+b_\beta .
\end{aligned}
$$
Put $w(b)=2\sin(\min\{\pi,b\}/2)$. For a target vertex $c_j$ in body coordinates the allowance beyond initial translation is $a^T_j=b_p+\|c_j\|w(b_\psi)$. All vertex allowances refer to the same nominal motion and hold uniformly over $\Theta_t$. In particular, a target already at its absorbing stop has zero displacement and retains its initial heading. If both moving and stopped states are compatible and the moving chart is inapplicable on the whole set, any common upper bound $s^+(h)$ on distance traveled gives $b_p(h)=s^+(h)+\hat s(h)$ by the triangle inequality, and $b_\psi(h)=\pi$ bounds the heading error. The initial relative-position allowance is taken uniformly from the sensor or observer bounds.

For the ego motion, collect $\nu_E$ and the uncertain parameters and actuator states in $y$ with $\dot y=f_y(y,u)$, including zero derivatives for persistent parameters. Let $e_0$ enclose the initial Euclidean error. For the same input, put $e_y=y-\hat y$. A one-sided bound $e_y^\top(f_y(y,u)-f_y(\hat y,u))\le\alpha(h)\|e_y\|^2$ on the forecast domain yields
$$
 \|e_y(h)\|\le e(h)=e_0\exp\!\left(\int_0^h\alpha(s)\,ds\right).
$$
This follows by differentiating $\|e_y\|^2$. On smooth charts it suffices to bound $\lambda_{\max}((A+A^\top)/2)$, $A=D_y f_y$, on every connecting segment, by the integral mean-value formula. An ordinary incremental Lipschitz bound $L$ also gives $\alpha=L$. The bound must cover all branches traversed. Let $b_v,b_r$ be $e(h)$ times the norms of the velocity and yaw-rate projections. Then $b_\theta(h)=\int_0^h b_r(x)\,dx$ bounds relative heading drift. Integrating the difference of rotated velocities gives the ego vertex allowance

$$
\begin{aligned}
 a_i^E(h)={}&\int_0^h\big(b_v(x)+\|\hat v(x)\|w(b_\theta(x))\big)\,dx\\
 &+\|e_i\|w(b_\theta(h)).
\end{aligned}
$$

**One polygon on a continuous time interval.** Fix a common input and $I_j=[a,b]$ of length $h_j$. At each endpoint $m\in\{a,b\}$ form the nominal footprint difference $Z_m=\widehat B_T(m)\oplus(-\widehat B_E(m))$ in the initial ego axes. Let $a_m$ bound the norm error of every relative vertex difference at $m$ for every $z\in\Theta_t$. If $r_\rho$ bounds initial relative-position error ($r_\rho=r_1$ on the ISS chart), the triangle inequality gives $a_m=r_\rho+\max_i a_i^E(m)+\max_\ell a_\ell^T(m)$. Assume that throughout $\Theta_t$ the relative vertex velocities are absolutely continuous on $I_j$ with $\|\ddot D_{i\ell}\|\le M_j$ almost everywhere. Summing the two rigid-body bounds $\|\ddot p\|+\|c\|(|\dot r|+r^2)$ for corner $c$ suffices. An interval with a velocity jump requires separate bounds on its smooth pieces or a bound covering the jump.

With $\mathbb B_2$ the closed unit disk, define
$$
 P_j=\operatorname{conv}(Z_a\cup Z_b),\qquad
 \varepsilon_j=\max_{m\in\{a,b\}} a_m+M_jh_j^2/8 .
$$
For any one physical trajectory and vertex pair, write $\theta=(h-a)/h_j$. The scalar interpolation remainder in every unit direction, followed by the supremum over directions, gives
$$
 \|D_{i\ell}(h)-(1-\theta)D_{i\ell}(a)-\theta D_{i\ell}(b)\|
 \le \tfrac12 M_j(h-a)(b-h).
$$
The chord between the corresponding nominal endpoints belongs to $P_j$. The norm of its endpoint-interpolation error is at most $\max\{a_a,a_b\}$. Since a footprint difference is the convex hull of its vertex differences, the entire true difference lies in $P_j\oplus\varepsilon_j\mathbb B_2$ at every instant in $I_j$.

Each endpoint polygon has at most eight vertices, hence $P_j$ has at most sixteen. Write its actual edge half-spaces as $n_e^\top x\le c_e$ with unit outward normals. In direction $-n_e$ the inflated polygon's lower support is $-c_e-\varepsilon_j$. Thus
$$
 s(P)=\max_e(-c_e),\qquad
 g(\Phi_h^u(z))\ge s(P_j)-\varepsilon_j\quad
 (z\in\Theta_t,\ h\in I_j). \tag{6a}
$$
On and inside $P$, $s(P)$ is the signed distance of the origin to its boundary. Outside, a nearest vertex can yield a larger Euclidean distance than the best edge projection. Consequently (6a) is a sufficient certificate. The supporting edge may change from one interval to the next. If compatible motions pass on opposite sides, their common convex enclosure can contain the origin even when each motion is safe. For a rectangle centered at the reference point, all four corner radii coincide. Under the above vertex bounds the maximum at a given endpoint then costs no extra margin across corners; taking the larger of the two endpoint allowances can still cost margin.

After handoff the steering and longitudinal commands are both zero. Write $\Phi_h^0$ for the resulting joint flow and let $\mathcal A_f$ contain the states that admit this handoff and a unique admissible zero-input trajectory for all future times. The terminal model is assumed to cover the subsequent physical motion. Fix $d_*>0$. With $g(z)$ denoting (5) at the relative pose of $z$, define
$$
 K_f=\{z\in\mathcal A_f:\ g(\Phi_h^0(z))\ge d_*\quad\forall h\ge0\}. \tag{7}
$$
For $z\in K_f$ and $s,h\ge0$, the suffix remains admissible and $g(\Phi_h^0(\Phi_s^0(z)))=g(\Phi_{s+h}^0(z))\ge d_*$. Hence $\Phi_s^0(K_f)\subseteq K_f$. Every nonempty information set contained in $K_f$ has this common continuation.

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
It suffices to check $A(0),A(V_+)\succeq\lambda D$ for some $\lambda>0$, since $A$ is affine in $v$. The endpoint $v=0$ only evaluates the affine matrix bound. They give $\dot E\le-2\lambda E$ on the forward-rolling domain. The bounds must hold uniformly over the admitted parameter family.

The speed region itself admits a finite invariance test. Under neutral input $\dot v_x=-b(v_x)+v_y r$, where $b=F_d/m$. Bound $0\le b(v)\le\ell v$ on $[0,V_+]$ with $\ell<2\lambda$. Since $|v_y r|\le c y^2$, $c=1/(2d)$, define
$$
 S=v_x+\frac{cy^2}{2\lambda},\qquad Q=v_x-\frac{cy^2}{2\lambda-\ell}.
$$
Substitution gives $\dot S\le0$, $\dot Q\ge-\ell Q$ and $y(h)\le y(0)e^{-\lambda h}$. For $S(0)\le V_+$, $Q(0)>0$ and $y(0)\le Y$, comparison gives $0<Q(0)e^{-\ell h}\le Q(h)\le v_x(h)\le S(h)\le V_+$. On every finite time interval these bounds and $y(h)\le Y$ keep the rolling solution bounded and away from $v_x=0$, so it continues. If $\lambda\ge\ell$, $y(0)\le kQ(0)$ preserves the sideslip cone $|v_y|\le k v_x$. The remaining state and actuator limits must admit the same continuation.

**Separation without forecasting the limiting heading.** Work with a continuous lift of $\psi_E$. Since $|r|\le y/d$, the interval
$$
 I=[\psi_E-\Gamma,\psi_E+\Gamma],\qquad \Gamma=y/(d\lambda)
$$
is nested along the coast since $|\dot\psi_E|\le-\dot\Gamma$ almost everywhere. Its limit is the single heading $\Psi_\infty=\psi_E+\int_0^\infty r(s)\,ds$, with $\Psi_\infty(\Phi_h^0(z))=\Psi_\infty(z)$ by additivity of the yaw integral. Take $\Gamma<\pi/2$. For any $\phi\in I$ and $n=\pm Je(\phi)$, the instantaneous projected speed of an ego material point $p$ satisfies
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

A fresh handoff may use a uniform entry margin $Q\ge q_0>0$. Only $Q(h)>0$ is needed along the continuation. For a uniform handoff test, the speed bounds must hold throughout $\mathcal X_t(H;u)$. Enclose all its heading sectors in one sector of width less than $\pi$. A single sign in the two endpoint tests suffices if the lower projections cover every compatible target sweep and ego footprint, and $W$ is bounded from above over the same set. For an unbounded arc initially directed along the longitudinal axis, the minimum longitudinal displacement is $-1/\kappa$ for $\kappa>0$. A uniform finite lower projection can therefore fail as $\kappa\downarrow0$, even though a target with zero curvature advances on a ray.

## 5. The predictive barrier and its time shift

Fix $d_*>0$ throughout the encounter. For $T>0$, let $\mathcal U_t(T)$ contain the common admissible controls, extended to $[0,\infty)$ by the terminal command. For some $H\le T$, $\mathcal X_t(H;u)\subseteq K_f$ and $u(h)=0$ for $h\ge H$. Actuator bounds and handoff apply to every compatible state. Choosing $H=T$ extends every feasible finite plan. Conversely, (7) ensures terminal membership at $T$ for every such extension. Its exact deficit and primary value are
$$
 c_t(h;u)=[d_*-G_t(h;u)]_+,\qquad D_t(u)=\int_0^\infty c_t(h;u)\,dh,\qquad
 \mathcal V(\Theta_t,T)=\inf_{u\in\mathcal U_t(T)}D_t(u). \tag{8}
$$
The integrand vanishes for $h\ge H$ and is the least nonnegative slack satisfying $G_t+\xi\ge d_*$. An empty feasible family has value $+\infty$. Among primary minimizers choose the least $J_{\rm CLF}(u)=\int_0^T(u-\bar u_t)^\top W(u-\bar u_t)\,dh$, where $W\succ0$ and $\bar u_t$ is the nominal path-following CLF forecast. This uses the accumulated deficit of the predictive barrier construction of Huang, Wang, Margellos and Goulart. [Predictive Control Barrier Functions](https://arxiv.org/abs/2502.08400)

**Main theorem.** On the feasible joint information states, assume true-state containment and (4), continuous footprint trajectories, admissibility under restriction and the terminal continuation (7), and attainment of (8). Then $\mathcal V(\cdot,T)$ is a trajectory-wise output-feedback control barrier function, with controlled invariant zero level.

**Proof.** Write $(\mathsf S_\delta f)(h)=f(h+\delta)$, so $\mathsf S_s\mathsf S_\delta=\mathsf S_{s+\delta}$. After applying the first $\delta$ units of $u$, $(\mathsf S_\delta u)(h)=0$ for $h\ge(H-\delta)_+$. By (4) and invariance under $\Phi^0$, the shifted plan reaches or remains in $K_f$ by that time. For any $T'\ge(H-\delta)_+$ it belongs to $\mathcal U_{t+\delta}(T')$. At matching physical times (4) restricts the infimum in (6) to a subset, so $c_{t+\delta}(h;\mathsf S_\delta u)\le(\mathsf S_\delta c_t(\cdot;u))(h)$. Integrating gives
$$
 D_{t+\delta}(\mathsf S_\delta u)+\int_0^\delta c_t(h;u)\,dh\le D_t(u). \tag{9}
$$
This gives recursive feasibility for every feasible input. At a primary minimizer $u^\star$, (9) gives $\mathcal V(\Theta_{t+\delta},T')+\int_0^\delta c_t(h;u^\star)\,dh\le\mathcal V(\Theta_t,T)$. Set $T'=T$. The value is nonincreasing along every compatible observation trajectory. From value zero, any strict shortfall on an individual continuous trajectory would incur positive integral on a time interval. Hence the zero level certifies $g\ge d_*$ and is controlled invariant. The corresponding upper Dini derivative is at most $-c_t(0;u^\star)$ since $c_t$ is a supremum of continuous individual deficits and is lower semicontinuous. This trajectory-wise statement requires no derivative of the value with respect to a set. $\square$

**One budget for a certified control.** Cover the preterminal interval with consecutive $I_j$. For an admissible plan $U$ satisfying terminal inclusion, (6a) yields a single density and budget
$$
 \xi_j(U)=[d_*+\varepsilon_j(U)-s(P_j(U))]_+,\qquad
 B(U)=\sum_j |I_j|\xi_j(U).
$$
Here $\xi(h)=\xi_j(U)$ on the half-open interval $I_j$ and $\xi(h)=0$ for $h\ge H$. Then $\mathcal V(\Theta_t,T)\le D_t(U)\le B(U)$. For a newly constructed certificate the control criterion is $\operatorname{lex\,min}_U(B(U),J_{\rm CLF}(U))$ under robust admissibility, terminal membership and the available common budget cap. A representable feasible nominal control with $B=J_{\rm CLF}=0$ attains both minima. The polygon approximation can reject a plan feasible for (8).

Restriction applies to $\xi$ just as it does to $u$. The original bound remains valid at every surviving physical time, even when a cut falls inside an interval. The plan family must admit the resulting shortened first interval and the certified terminal tail, with the actual actuator state at the cut. If the new intervals or outer enclosures differ, (9) alone says nothing about a freshly computed polygon budget. The inherited density on the original intervals supplies the feasible continuation. New certificates may replace it when their common budget satisfies
$$
 B_{t+\delta}\le\int_\delta^\infty \xi_t(h)\,dh
 =B_t-\int_0^\delta \xi_t(h)\,dh . \tag{10}
$$
At first admission a feasible certificate is required. On an executed prefix its density dominates the physical deficit. For locally finite plan changes covering the encounter, let $C(t)=\int_a^t[d_*-g(z(s))]_+\,ds$ and let $B_{\rm rem}(t)$ be the remaining integral of the active density. Between changes $\frac{d}{dt}(C+B_{\rm rem})\le0$ almost everywhere. At a change (10) gives the same inequality across the jump. Thus
$$
 C(t)+B_{\rm rem}(t)\le B_a. \tag{11}
$$
In particular, $B_a=0$ preserves $d_*$. If $g(z(a))\ge d_*$ and the realized clearance is $L_g$-Lipschitz with $L_g>0$, a current shortfall $q$ costs at least $q^2/(2L_g)$ by integrating the backward triangle with slope $L_g$. Hence $g(z(t))\ge d_*-\sqrt{2L_gB_a}$, strictly positive when $2L_gB_a<d_*^2$. One valid $L_g$ is the sum of both center-speed bounds and both products of maximum corner radius and yaw-rate bound. For $L_g=0$ the initial clearance persists. A positive budget by itself permits contact. The guarantee covers the active encounter under the stated physical contract. Confirmed departure ends it and any later detection requires fresh admission.
