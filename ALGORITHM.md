# Predictive collision avoidance with ellipsoidal estimation and feedback at every step

## 1. Problem and physical dynamics

A vehicle follows a prescribed path at reference speed $V_{\rm ref}>0$. During an encounter it observes the other vehicle's relative position at sample times within sensing radius $R_d$. The objective is one causal steering and longitudinal command that preserves physical separation and allows nominal cruise whenever compatible with safety. The two footprints are congruent closed rectangles. The ego prediction uses the forward-rolling domain $v_x>0$. The observer bounds target motion and estimates a nominal trajectory on positive-speed arcs.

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

### Relative motion in the measured coordinates

Put $\rho=R_E^\top (p_T-p)$ and $R_{ET}=R_E^\top R_T$. The measured target quantity is $\rho$.

Let $q=R_E^\top \dot p_T$, $s_B=R_E^\top \ddot p_T$, $d_B=q/V$, $\Omega=\kappa V$, and write $\nabla_r z=\dot z+rJz$ for differentiation of a world vector expressed in rotating ego axes. Then $s_B=A d_B+V\Omega Jd_B$ and $\nabla_r d_B=\Omega Jd_B$. Since $\dot\Omega=\kappa A$, differentiation gives the nonlinear relative motion model (NRMM).
$$
 \nabla_r\rho=q-v,\qquad \nabla_r q=s_B,\qquad
 \nabla_r s_B=-\Omega^2q+3A\Omega Jd_B. \tag{2}
$$
Conversely, for $V=\|q\|>0$ recover $A=d_B^\top s_B$, $N=(Jd_B)^\top s_B$, $\Omega=N/V$ and $\kappa=N/V^2$. Along (2), $\dot V=A$, $\dot A=\Omega N-\Omega^2 V=0$ and $\dot N=-A\Omega+3A\Omega=2A\Omega$, hence $\dot\kappa=0$. The physical body yaw is $\psi_T=\psi+\operatorname{atan2}(q_y,q_x)-\arcsin(l_T\kappa)$ modulo $2\pi$. Substitution recovers (1), the same relative-position output and the same four body corners for every admissible ego input. These maps give a bijection of moving trajectories on $|l_T\kappa|<1$. At an absorbing stop the pose is supplied by the forward motion law.

## 2. Invariant ellipsoidal observers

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

At the current time $t$ let $z$ contain the ego and target states, persistent parameters, actuator state and any sensor bias $\eta$. The current joint physical domain imposes $V\ge0$, $|l_T\kappa|<1$ and $\beta=\arcsin(l_T\kappa)$. Relative position, ego position, yaw rate and body-frame inertial acceleration obey
$$
 \begin{aligned}
 y_\rho&=R_{E,z}^\top(p_{T,z}-p_z)+\eta_\rho+n_\rho,&
 y_p&=p_z+\eta_p+n_p,\\
 y_r&=r_z+\eta_r+n_r,&
 y_a&=\dot v_z+r_zJv_z+\eta_a+n_a .
 \end{aligned}
$$
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. Use synchronized endpoint GNSS and radar fixes and completed IMU intervals. Residual bounds include hold and bias errors over the entire interval. The compensated relative position is $\rho_m=y_\rho-\hat\eta_\rho$. Its residual $e_\rho=\rho_m-\rho=(\eta_\rho-\hat\eta_\rho)+n_\rho$ has bound $\|e_\rho\|\le\epsilon_\rho$, for example the sum of the bias-compensation and noise bounds. The sensor-frame bias persists throughout the encounter. With $w_E=R_Ev$ the inertial ego velocity, define $p_m,a_m,r_m$ by subtracting the corresponding bias estimates from $y_p,y_a,y_r$. Assume $|p_m-p|\le\epsilon_p$, $|a_m-(\dot v+rJv)|\le\epsilon_a$ and $|r_m-r|\le\epsilon_r$.

**Implementation scope.** A raw block with an explicit ellipsoidal
prior selects the sampled observer and the certificate path described
here. Existing callers without that prior retain their original
conditioning path. The sampled implementation assumes compensated
measurements, bounded hold errors, known target dimensions, exact held
commands and a supplied continuation contract. The predictive feedback mode uses the current command as the
only common hold. Its finite table requires covering handoff and
successor images. The earlier common-prefix mode remains available. The separately certified
neutral law also supplies the seed of the finite feedback construction. The following
proofs require covering arithmetic throughout. Ordinary floating-point
evaluation alone does not establish those premises.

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

On a moving arc abbreviate $(V_C,A_C,\kappa_C)$ by $(V,A,\kappa)$.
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

The basic predictor also applies to absolutely continuous
target acceleration with independently supplied bounds.
A jump requires a separate allowance.

### Prediction From a Completed IMU Interval

Use local time $t\in[0,h]$ and $\theta(t)=\int_0^t r_m(u)\,du$.
The scalar rotation commutes with $N$ and $N^3=0$, so

$$
 \begin{aligned}T(t)&=e^{Nt}=\begin{bmatrix}1&t&t^2/2\\0&1&t\\0&0&1\end{bmatrix},\\
 \Phi_m(h,t)&=e^{-\mathrm i(\theta(h)-\theta(t))}T(h-t).\end{aligned}
$$

For $j=0,1$ form $I_j=\int_0^h(h-t)^j e^{\mathrm i\theta(t)}a_m(t)\,dt$.
With a nominal jerk $\hat j_C$ in instantaneous ego axes,
variation of constants gives

$$
\begin{aligned}
 c_k&=\int_0^h T(h-t)(0,0,e^{\mathrm i\theta(t)}\hat j_C(t))^\top\,dt,\\
 \hat X^-&=e^{-\mathrm i\theta(h)}
 \big[T(h)\hat X_k-(I_1,I_0,0)^\top+c_k\big].
\end{aligned}
$$

The basic choice is $c_k=0$. For one constant hold and
$z=\mathrm i r_m h$, the two factors multiplying $a_m h$ and
$a_m h^2$ are $(e^z-1)/z$ and $(e^z-1-z)/z^2$, with limits
$1$ and $1/2$. To append a hold of length $l$, first add
$lI_0$ to $I_1$, then add both local integrals rotated by
the accumulated phase and advance the phase.

Let $e=X-\hat X$, $n_r=r_m-r$, $n_a=a_m-a_E$ denote
residual errors after compensation. Subtraction gives

$$
\begin{aligned}
 \dot e&=(N-\mathrm i r_m I)e+\xi,\\
 \xi&=\mathrm i n_r X+(0,n_a,j_C-\hat j_C)^\top.
\end{aligned}
$$

Set $C=L_C+\sup|a_m|+\epsilon_a$, $u_0=|\hat s_k|+R_s$,
$U=u_0+hC$ and $D=|\hat\rho_k|+R_\rho+hu_0+h^2 C/2$.
Integration in frozen axes gives $|s|\le U$, $|\rho|\le D$.
For $|j_C-\hat j_C|\le B_k$ throughout the hold, take

$$
 b=(\epsilon_rD,\epsilon_a+\epsilon_r U,B_k+\epsilon_r L_C)^\top.
$$

Thus $|\xi_i|\le b_i$. For zero nominal jerk use $B_k=J_m$.

### Separate Disturbance Channels

Write $T=T(h)$ locally and fix a real symmetric metric
$W\succ0$. For $\tilde e=e^{-\mathrm i\theta(h)}e_k$,
$\tilde e^*W\tilde e=e_k^*We_k$. Thus the common rotation
drops out of the design for every measured yaw history.
The real metric in planar block order is $W\otimes I_2$.
Gyro error remains in the forcing.
For any shape $P\succ0$, the ellipsoid $e^*P^{-1}e\le1$
is equivalent to $|le|^2\le lPl^*$ for every complex row
$l$ by Cauchy--Schwarz and the choice $l=e^*P^{-1}$.
Thus $R_i=\sqrt{P_{ii}}$ bounds component $i$.

Choose uniform bounds $\bar D,\bar U,\bar B$ on range,
relative speed and smooth jerk mismatch over every
admitted hold. For example, check $D,U,B_k$ above against
these bounds. Use $\bar B=J_m$ with the basic predictor
and allow a nonlinear correction only if covered.
Let $\bar b$ denote $b$ evaluated at these uniform bounds.
For column $E_j$ of the identity define

$$
 Q_j=h\bar b_j^2\int_0^h T(t)E_j E_j^\top T(t)^\top dt
 =G_j G_j^\top .
$$

The contribution $d_j$ of $\xi_j$ is the integral of
$\Phi_m(h,t)E_j\xi_j(t)$. For any complex row $l$,
integral Cauchy--Schwarz gives $|ld_j|^2\le lQ_jl^*$.
Rows orthogonal to the range of $G_j$ annihilate $d_j$.
Applying the same bound to the minimum-norm preimage
using $l=d_j^*Q_j^\dagger$ gives $d_j=G_jw_j$ with
$\|w_j\|\le1$, including singular $Q_j$. For instance,

$$
 Q_3=\bar b_3^2\begin{bmatrix}
 h^6/20&h^5/8&h^4/6\\
 h^5/8&h^4/3&h^3/2\\
 h^4/6&h^3/2&h^2
 \end{bmatrix}.
$$

Omit zero channels. Include the separate stop channel
of the nonlinear prediction and stop analysis below whenever a stop is possible.
With $p$ active channels the prior error is

$$
 e^-=\mathcal A\chi,\quad
 \mathcal A=[T\ G_1\ \cdots\ G_p],\quad
 \chi=(\tilde e^\top,w_1^\top,\ldots,w_p^\top)^\top .
$$

This product cover allows arbitrary dependence among errors.

### Offline Invariant Ellipsoid Synthesis

For radar use $H_o=(1,0,0)$ and $y=\rho_m$ with error
radius $\epsilon=\epsilon_\rho>0$. A positive overbound
also accommodates an exact sensor. Fix $0<\alpha<1$
and choose positive $\beta_j,\gamma$ with
$\alpha+\sum_j\beta_j+\gamma=1$. For consecutive metrics
$W,W_+\succ0$ impose the linear matrix inequality (LMI)

$$
\begin{aligned}
 \mathcal D&=\operatorname{diag}(\alpha W,\beta_1 I,\ldots,\beta_p I),\\
 0&\preceq\mathcal D+\mathcal A^\top
 \left(\gamma H_o^\top H_o/\epsilon^2-W_+\right)\mathcal A .
\end{aligned}
$$

At steady operation set $W_+=W=W_\infty$ and
$P_\infty=W_\infty^{-1}$. Compute offline

$$
\begin{aligned}
 M&=TW^{-1}T^\top/\alpha+\sum_j Q_j/\beta_j,\\
 \mathcal R&=\epsilon^2/\gamma,\qquad S=H_o M H_o^\top+\mathcal R,\\
 K&=MH_o^\top/S,\qquad \Pi=M-SKK^\top .
\end{aligned}
$$

These matrices depend only on the design phase.

To limit the loss in the controller, use the three rows
from the directional tests below. For lookahead $\lambda\ge h$
and contraction $0\le\eta<1$, take

$$
 \begin{aligned}
 l_1&=(1,0,0),\qquad l_2=(1,\lambda,0),\\
 l_3&=\ell_\eta/(1-\eta),\quad
 \ell_\eta=(1-\eta,\lambda(1-\eta)+h,\lambda h+h^2/2).
 \end{aligned}
$$

The normalization converts the moment constraint into
meters of clearance loss. Minimize $t$ subject to
the metric LMI, the weight conditions and

$$
 \begin{bmatrix}t&l_j\\l_j^\top&W_\infty\end{bmatrix}
 \succeq0,\qquad j=1,2,3 .
$$

The Schur complement bounds $l_jP_\infty l_j^\top$ by
$t$. Thus $\sqrt t$ bounds all three invariant support
radii in meters. A separate cap on the first radius may
be imposed in the same way. This semidefinite program
is convex for fixed $\alpha$. Compare feasible designs
over an offline grid of $\alpha$ values. The objective
bounds the estimation terms alone.

### Innovation Dissipation and Online Scaling

**Sampled coverage.**
Assume the channel and sensor bounds and a feasible
metric sequence. Write $V_k=e_k^*W_ke_k$. At each
sample let $\nu=y-H_o\hat X^-$ and update the center by
$\hat X_{k+1}=\hat X^-+K\nu$. Then

$$
 V_{k+1}+|\nu|^2/S
 \le \alpha V_k+\sum_j\beta_j\|w_j\|^2+
 \gamma |y-H_o X_{k+1}|^2/\epsilon^2 .
$$

Before processing the endpoint fix, bound each smooth
channel over the completed hold by $b_{j,k}\le\bar b_j$.
For active channels define

$$
 \delta_{j,k}=b_{j,k}/\bar b_j,\qquad
 \omega_k=\gamma+\sum_j\beta_j\delta_{j,k}^2 .
$$

For the jump channel take $\delta_{J,k}=0$ when a stop
is excluded and one otherwise. An omitted channel must
remain zero. A bound above its design limit invalidates
the test. Given $V_k\le\tau_k$ and $0<\eta_0\le1$, use

$$
 \boxed{\begin{aligned}
 \tau^-&=\alpha\tau_k+\omega_k,\\
 \tau_{k+1}&=\max\{\eta_0\tau^-,\,\tau^--|\nu|^2/S\},\\
 P_{k+1}&=\tau_{k+1}\Pi\preceq\tau_{k+1}W_{k+1}^{-1}.
 \end{aligned}}
$$

Then $V_{k+1}\le\tau_{k+1}$ and the controller receives
the tighter shape $P_{k+1}$ with
$e_{k+1}^*P_{k+1}^{-1}e_{k+1}\le1$.

**Proof.**
Since $T$ is invertible, $M=\mathcal A\mathcal D^{-1}
\mathcal A^\top\succ0$. At $\mathcal A\chi=x$ the
minimum of $\chi^*\mathcal D\chi$ is $x^*M^{-1}x$,
attained by $\mathcal D^{-1}\mathcal A^\top M^{-1}x$.
Thus the metric LMI is equivalent to

$$
 \Pi^{-1}=M^{-1}+H_o^\top H_o/\mathcal R\succeq W_+ .
$$

For $x=e^-$ the actual channel vector gives
$x^*M^{-1}x\le\alpha V_k+\sum_j\beta_j\|w_j\|^2$.
Complete the square using $e_{k+1}=x-K\nu$,

$$
 x^*M^{-1}x+\frac{|\nu-H_o x|^2}{\mathcal R}
 =e_{k+1}^*\Pi^{-1}e_{k+1}+\frac{|\nu|^2}{S}.
$$

The sensor residual is $\nu-H_o x$. This proves
the dissipation inequality even with $\Pi^{-1}$ in the next
energy. Repeating the integral estimate with $b_{j,k}$
gives $|ld_j|^2\le\delta_{j,k}^2 lQ_j l^*$ for every
$l$. The minimum-norm representation therefore admits
$\|w_j\|\le\delta_{j,k}$, including when $\delta_{j,k}=0$.
The weighted sum is thus bounded by
$\alpha V_k+\omega_k\le\tau^-$. Since
$\gamma\le\omega_k\le1-\alpha$, the uniform design
bound still holds.
The relative floor only enlarges the resulting positive semidefinite
cover and keeps the reported shape invertible.
$\square$
Reject $|\nu|^2>S\tau^-$ before applying the floor.
Passing this test alone cannot validate the model.
Only one error scale per observer evolves online. The stored
gain, weights and $\Pi$ come from the phase that
produced the fix. Neither the gain nor the shape
requires recomputation when the ratios change.

**Invariance and convergence.**
The unit error ellipsoid is robustly positively invariant
in the fixed phase while the stated bounds hold.
With zero process and sensor errors,
$\|e_k\|_{W_\infty}\le\alpha^{k/2}\|e_0\|_{W_\infty}$
when starting in that phase. For every $i\ge1$ there,

$$
 \tau_{k+i}\le\alpha^i\tau_k+
 \sum_{j=0}^{i-1}\alpha^{i-1-j}\omega_{k+j}.
$$

In particular,

$$
\begin{aligned}
 \tau_{k+i}&\le1+\alpha^i(\tau_k-1),\\
 P_{k+i}&\preceq[1+\alpha^i(\tau_k-1)]P_\infty .
\end{aligned}
$$

**Proof.**
The forcing terms in the dissipation inequality sum to at
most $1-\alpha$ and vanish for zero disturbances.
Iterate the respective inequalities. Since both entries
of the maximum in the scale update are at most $\tau^-$,
iteration also proves the future bound.
$\square$
If $d_k^{o}$ denotes the sum of the two forcing terms,
iteration gives the input-to-state bound

$$
 V_k\le\alpha^k V_0+
 \frac{1-\alpha^k}{1-\alpha}\sup_{0\le j<k}d_j^{o} .
$$

If $\omega_{k+j}\le\bar\omega<1-\alpha$ on all reachable
holds in a region, summing the geometric series gives

$$
 \tau_{k+i}\le\alpha^i\tau_k+
 \frac{1-\alpha^i}{1-\alpha}\bar\omega .
$$

An infinite stay gives $\limsup_{i\to\infty}\tau_{k+i}
\le\bar\omega/(1-\alpha)<1$. A small current ratio alone
cannot justify this future bound. Unknown ratios may
always be bounded by one within the design domain.

### Finite Transition and Ego Translation

For $n$ covering component radii $r_i>0$, initialize with
$P_0=n\operatorname{diag}(r_i^2)$, since the average of
the normalized squares is at most one. Immediate use of
$W_\infty$ requires a covering scale, for example
$\tau_0=\lambda_{\max}(P_0^{1/2}W_\infty P_0^{1/2})$.
A large mismatch can make this bound loose.

Alternatively start with $W_0=P_0^{-1}$, $\tau_0=1$.
Impose the metric LMI for each transition, ending
at $W_L=W_\infty$ with the steady inequality also imposed.
For fixed contractions this is a finite family of LMIs.
One construction sets $W_{k+1}^{-1}=\Pi_k$ on intermediate
steps and checks $\Pi_{L-1}\preceq P_\infty$ at handoff.
If needed enlarge $P_\infty$ by a factor $c\ge1$ and
recompute its gain. The steady LMI remains feasible
because replacing $W_\infty$ by $W_\infty/c$ gives a
convex combination of the original inequality and its
positive semidefinite left side at zero metric.
Recheck the directional radii after enlargement.
For varying weights, multiply $\tau_k$ by
$\prod_{r=k}^{k+i-1}\alpha_r$ and each $\omega_j$ by
$\prod_{r=j+1}^{k+i-1}\alpha_r$ in the iterated bound.
Empty products equal one. Use the destination metric. In particular
$\sup_{i\ge0}\tau_{k+i}\le\max\{1,\tau_k\}$.

For ego translation let $Z=(p_E,b_E)^\top$, $q=e^{\mathrm i\psi_E}$
and $b_E=qv$. Then $\dot Z=(b_E,qa_E)^\top$.
Maintain a unit heading center $q_c$ and chord bound
$|q-q_c|\le r_q$ separately. With the same IMU integrals,

$$
\begin{aligned}
 T_E&=\begin{bmatrix}1&h\\0&1\end{bmatrix},\quad
 \hat Z^-=T_E\hat Z_k+q_c(I_1,I_0)^\top,\\
 q_c^+&=e^{\mathrm i\theta(h)}q_c,\quad
 r_q^+=\min\{2,r_q+h\epsilon_r\}.
\end{aligned}
$$

For a prior disk $|q-\hat q|\le R_q$ intersecting the unit
circle, normalize a nonzero center and initialize
$r_q=\min\{2,\sqrt{(R_q^2-(1-|\hat q|)^2)/|\hat q|}\}$
by expanding the squared distance. At zero center take any
unit direction and $r_q=2$. Reject an empty intersection.
The phase error grows by at most $t\epsilon_r$ in chord
distance. Thus the inertial acceleration mismatch is
bounded over the hold by the local channel limit
$\epsilon_a+\sup|a_m|r_q^+$.
Use its offline maximum in channel two of the channel integral
with $T_E$. Apply the same synthesis and scalar update
with $H_o=(1,0)$ and $(p_m,\epsilon_p)$. The rows
$(1,0),(1,\lambda)$ bound position and extrapolated
position. The velocity readout satisfies

$$
 \hat v=\bar q_c\hat b_E,\qquad R_v=R_b+|\hat b_E|r_q .
$$

Indeed $v-\hat v=\bar q(b_E-\hat b_E)+
(\bar q-\bar q_c)\hat b_E$ and $|q|=1$.
At zero acceleration GNSS cannot distinguish headings at
fixed inertial velocity. No heading contraction is assumed.

### Target Motion Recovery


Write $R_a$ for the target acceleration radius. Set $\hat w=\hat v+\hat s$, $R_w=R_v+R_s$, $\hat V=|\hat w|$.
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

### Nonlinear Prediction and Stops

For a moving arc in axes fixed at the left endpoint set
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
When speed is resolved and both arcs stay moving, use
left-end estimates in

$$
 c_k=\begin{bmatrix}
 \hat D(h)-h\hat w-h^2\hat a_C/2\\
 \hat w_h-\hat w-h\hat a_C\\
 \hat a_h-\hat a_C
 \end{bmatrix}.
$$

These are the three jerk integrals in the nominal prediction.
Indeed differentiation gives the jerk in instantaneous axes
$wu_t(-\omega^2u_t^2+3\mathrm i\sigma\omega)e^{\mathrm i(\phi_t-\theta_{\rm true}(t))}$.
Use the measured gyro phase in its nominal counterpart.
For $W=\hat V$, $s_0=|\hat\sigma|$, $o=|\hat\omega|$,
$u_*=\max(1,1+h\hat\sigma)$, use

$$
 \hat J_m=Wu_*\sqrt{o^4u_*^4+9s_0^2o^2}.
$$

A second bound follows by expanding every monomial of
the amplitude difference. Each term contains at least
one error factor. Replacing coefficients by absolute
values, time by $h$, and errors by their bounds gives
the increment of the positive polynomial

$$
 f(W,s,o)=W(1+hs)\{o^2(1+hs)^2+3so\}.
$$

The phase difference is bounded by integrating the gyro
error and subtracting the two quadratics $\phi_t$. Thus

$$
\begin{aligned}
 \delta&=\min\{2,h(\epsilon_r+R_z)
             +h^2((s_0+o)R_z+R_z^2)/2\},\\
 B_{\rm loc}&=f(W+R_w,s_0+R_z,o+R_z)\\
 &\quad-f(W,s_0,o)+\delta f(W,s_0,o),\\
 B_k&=\min\{J_m+\hat J_m,B_{\rm loc}\}.
\end{aligned}
$$

Use the basic predictor if $\hat u_h\le0$ or motion is
unresolved. For a possible absorbing stop ($V_-\le h\bar A$
suffices to trigger the guard), use the basic predictor
and account for a single acceleration jump of magnitude
at most $\bar A$ to zero. The transition maps this jump
into component bounds $d_J=\bar A(h^2/2,h,1)^\top$.
Include $G_J=\sqrt3\operatorname{diag}(d_J)$ in the
offline design since the normalized squared components
sum to at most one. Set the jump ratio to zero
only when every compatible trajectory
excludes a jump. Absorbed poses
stay fixed. The jump is outside the smooth jerk bound.

Prepare the tables offline with `nrmmInvariantDesign` after fixing the
bounds, controller period and safety directions in `nrmmEllipsoidConfig`.
The MATLAB implementation uses a strictly feasible log-determinant
barrier for the steady semidefinite program at each trial contraction. It compares the
directional radii after terminal enlargement. Intermediate steps use
the equality construction. By default they retain the steady weights.
An optional `radarInitialAlpha` rescales the first process and sensor
weights proportionally to sum to one minus that contraction. Both
the transition and the final inclusion use the resulting schedule. The computed tables
are feasible candidates subject to numerical verification. A finite
grid and solver tolerance give no global optimality guarantee.
With no process channels the steady information equality is linear.
The fixed period and disturbance domain apply at every scheduled fix.
The `ellipsoidBudget` action takes a table, phase, scale and covering
bounds in physical order. Radar uses three smooth bounds and the jump
amplitude. GNSS uses the translation acceleration bound. Check all
channels before omitting zero columns. At a future node enclose the
range of prior scales before using the innovation interval test.
The upper bound alone suffices for a radius. Slopes can have either
sign, so retain both ends of the slope interval. With a scale range,
`terminalSafeSet.innovationRows` bounds slope and width separately.
When only the scale varies, intersect the two scalar endpoint tests
to retain their exact dependence. Regenerate older tables that lack
the channel limits and per-phase weights.
If a whole-interval bound exceeds its design limit, a new certificate
cannot rely on that update. A change of period or sensor limits requires
a matching table. During the transition the first gain acts on the
admission prior and the last transition gain produces the first bound
inside the steady ellipsoid.
Online, retain the centers, scales, schedule index, heading set and
current output shapes. Use the left endpoint for the optional nonlinear
prediction and preintegrate the completed IMU interval before both fixes.
A failed consistency or shape
check invalidates a fresh bound. A stored certificate remains usable
only under its own unchanged assumptions.

## 3. Prediction in the current decision frame

### Projecting the Joint Error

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

At an absorbing stop add the acceleration jump times
half the squared remaining time to $\mathcal J_C$.

**Forecast disk.**
Compute $\hat p$ from the frozen-frame identity with estimated state
and nominal integrals. Suppose $B_E(t,u)$ and $B_C(t)$
bound the acceleration and smooth jerk errors in frozen
axes over the entire forecast. Then

$$
\boxed{\begin{aligned}
 |p-\hat p|&\le R_p=\sqrt{L P_k L^\top}+R_E+R_C,\\
 R_E&=\int_0^\tau(\tau-t)B_E(t,u)\,dt,\\
 R_C&=\int_0^\tau(\tau-t)^2 B_C(t)/2\,dt+R_J .
\end{aligned}}
$$

Here $R_E$ denotes a scalar radius in this formula.
Use $R_J=0$ on moving arcs and $\bar A\tau^2/2$ with
zero nominal jerk when a stop is possible.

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
For a substep of length $l$ from set $Y$, seek a box $D$
with $Y+[0,l]f_E(D,u)\subset\operatorname{int}D$.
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
estimate. For a moving initial state integrate
$S=\int_0^\tau[V+At]_+dt$ at the lower and upper parameter
endpoints. Monotonicity gives $S\in[S_-,S_+]$. Write
$D=\int_0^S e^{\mathrm i(\gamma+\kappa l)}dl$, with initial
course $\gamma$ in frozen axes. For nominal arc length
$\hat S\ge0$, set $s_m=\min(S_+,\hat S)$ and
$\Delta_S=\max_\pm|S_\pm-\hat S|$. Comparing common arc
length first, then bounding the unmatched length, gives

$$
 |D-\hat D|\le\Delta_S+\int_0^{s_m}
                 \min(2,\eta_d+l R_\kappa)\,dl .
$$

This requires resolved speed. For braking, clip each travel
integral at its own stopping time. Propagate body yaw by adding
$\kappa S$ to the initial yaw interval. For unresolved
motion allow the full circle and include rest.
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
physical axis. For a sample period $h>0$ choose a lookahead
$\lambda\ge h$ and $0\le\eta<1$. Set

$$
 z_n=q_n+\lambda v_n,\qquad c_h=\lambda h+h^2/2 .
\tag{3a}
$$

Subscripts $i$ and $+$ below denote the current and
next sample. Project the frozen-frame identity and its first
derivative and add them with weights $1,\lambda$. With
$X_n=(q_n,v_n,a_n)^\top$ this gives

$$
\begin{aligned}
 z_{n,+}-\eta z_{n,i}&=\ell_\eta X_{n,i}-M_E(u)+M_C,\\
 \ell_\eta&=(1-\eta,\lambda(1-\eta)+h,c_h),\\
 M_E(u)&=\int_0^h(\lambda+h-t)n^\top\ddot p_E(t)\,dt,\\
 M_C&=\int_{(0,h]} c_{h-t}\,d a_n(t).
\end{aligned}
\tag{3b}
$$

Use local time and right-continuous acceleration.
The continuous part of $d a_n$ is projected inertial
jerk times $dt$. At an absorbing stop the acceleration
jump has magnitude at most $\bar A$. Since $c_t$ increases,

$$
 |M_C|\le D_C=J_m(\lambda h^2/2+h^3/6)+\chi_s\bar A c_h ,
\tag{3c}
$$

where $\chi_s=1$ unless a stop in the hold is excluded.
The velocity remains continuous at the stop.

Represent $n$ in the current body frame by its estimated
unit vector $\hat n_i=R(\hat\psi_{E,i})^\top n$, using
the normalized heading output. The true vector differs
by at most $r_q$. For a real row $l$ define

$$
 b_i(l)=\hat n_i^\top(l\hat X_i)-r_q|l\hat X_i|
                  -\sqrt{lP_i l^\top}.
\tag{3d}
$$

Here the complex number $l\hat X_i$ denotes a planar
vector. Project the estimation error along the true unit
axis and use the chord bound on the center. This proves
$lX_{n,i}\ge b_i(l)$, with no independence assumption.

For $r_q\ge1$ the preceding lower bound is negative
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
equal to $r_q$ for the inertial axis and zero for the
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
For the last row include all possible stop allowances in (3c).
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

### Conditional Bounds Over a Radar Innovation

Fix a relative radar prior $(\hat X^-,M,K,S,\tau^-)$ and one
known body axis $m$ of unit length. The normalized
innovation $\zeta=\nu/\sqrt{S\tau^-}$ is planar and $|\zeta|\le1$
by sampled coverage. For a real row $l$, set

$$
 \begin{aligned}
 x&=m^\top\zeta,\qquad c=m^\top(l\hat X^-),\\
 a&=\sqrt{S\tau^-}\,lK,\qquad \sigma=\sqrt{\tau^-l\Pi l^\top}.
 \end{aligned}
$$

The relative gain is real. Here $P_i$ denotes
the output shape, initialized by the prior and subsequently
given by the scale times the preceding phase's $\Pi$.
Let $b^+(l)$ be
(3d) after this update with known heading.

**Directional innovation envelope.**
Over the full innovation disk, the conditional minimum
of $b^+(l)$ at projection $x\in[-1,1]$ is

$$
 f_l(x)=c+ax-\sigma\sqrt{\max\{\eta_0,1-x^2\}} .
\tag{3d.2}
$$

Its unconditional minimum is

$$
 c-\max\{\sqrt{\tau^-lMl^\top},\,|a|+\sigma\sqrt{\eta_0}\}.
\tag{3d.3}
$$

**Proof.**
At fixed $x$ the projected center is $c+ax$. The largest
posterior radius occurs at $\zeta=xm$ since $|\zeta|\ge|x|$.
For the unconditional loss maximize the larger of
$-ax+\sigma\sqrt{1-x^2}$ and $-ax+\sigma\sqrt{\eta_0}$.
The second maximum is attained at an endpoint. The first
is $\sqrt{a^2+\sigma^2}$ by Cauchy--Schwarz, attained at
$x=-a/\sqrt{a^2+\sigma^2}$ unless both coefficients vanish.
Use $\Pi=M-SKK^\top$ to obtain (3d.3).
$\square$

In the zero-floor limit a common action tested against
the entire disk recovers exactly the support penalty
$\sqrt{\tau^-lMl^\top}$. Here $M$ is the inflated shape in
the offline gain formulas. Compatible histories can occupy a
strict subset of the disk. In that case the formula is
a sufficient bound and a fixed action may also benefit
from restricting the innovations.

For a finite action menu, impose all required rows
$f_l(x)\ge d_l$ for each action, possibly with different
thresholds. With $b=c-d_l$ each row is equivalent to

$$
 \begin{aligned}
 b+ax&\ge\sigma\sqrt{\eta_0},\\
 (a^2+\sigma^2)x^2+2abx+b^2-\sigma^2&\ge0 .
 \end{aligned}
\tag{3d.4}
$$

The first inequality retains the sign lost by squaring.
For action $j$, intersect the intervals for all its
rows with its certified observation region to obtain
$\mathcal S_j$. The coverage test is
$$
 \bigcup_j\mathcal S_j=[-1,1]
 \iff \forall x\in[-1,1]\ \exists j:\ x\in\mathcal S_j .
\tag{3d.5}
$$
Select a covering action after observing $x$.
Touching closed endpoints suffice. A gap leaves the
full disk uncertified.

There is a limit to the gain from switching. If the
only action-dependent test is $f_l(x)\ge d_j$ for one
common row, the action with smallest $d_j$ covers the
union. A strict advantage requires competing restrictions,
such as clearance and a lower speed limit.

All rows must use the same observable projection.
For a body axis selected before the measurement, take $m=m_i$.
Choosing among projections after observing the innovation
requires joint coverage. For a fixed inertial axis with
uncertain heading take $m=\hat n_i$ and subtract a uniform
upper bound on $r_q|l\hat X^+|$ from $c$. Over a prior
family use a lower bound on the adjusted $c$, an upper
bound on $\sigma$ and impose both endpoint slopes of an
interval enclosing $a$. Their minimum gives the
worst slope for either sign of $x$. Include the range
of $\tau^-$ over all compatible preceding holds, with
their local bounds and scheduled weights. If only
$\tau^-$ varies, the row is affine in $\sqrt{\tau^-}$
at fixed $x$, so testing both endpoint scales is exact
over that interval. Retain both stop branches
when necessary. Different axes require joint treatment.
Every selected action must cover all hidden states sharing
the observed data, including the other sensors and the
unobserved component of $\zeta$.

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
constraints, stop mode and actuator memory. Let $\mathcal O_k$
be an outer cover obtained by imposing both observer bounds
on common physical variables together with the sensor and
model constraints. A new plan must cover all of $\mathcal O_k$.
Denote joint flow by $\Phi_h^u$, the exact forecast by
$\mathcal X_t(h;u)=\Phi_h^u(\Theta_t)$ and the stored
first endpoint cover by $D_1$. Express both covers at the
same physical time and in common coordinates, retaining
the original frame of each certificate.
Include both centers and scales, the heading set,
gain schedule and current phase in the joint state.
All successor tests must cover the design domain of
each required update. In set images $\Phi_h^u$ takes the union
over compatible future measurements and updates. In a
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
Sampled coverage applies to each compatible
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
motions, sensor readings and observer updates. Define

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
cover their union, including phases, scales and actuator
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

In the fixed phase with scale at most one, take
$\bar P=P_\infty$. For a larger entry scale multiply
by its upper bound. Include the finite transition
shapes in a common upper bound if needed.
If the model errors and stop term
also have uniform bounds, the one-hold radius satisfies

$$
 R_{p,i}(h)\le\sqrt{L(h)\bar P L(h)^\top}
 +\bar B_E h^2/2+\bar B_C h^3/6+\bar R_J(h).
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
preserve the handoff relation, including actuator memory and any
target stop.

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

1. **Observe.** Initialize from covering priors or preintegrate and
   compute whole-hold channel ratios, check the normalized innovations
   and update both scales and the heading set as in Section 2.
2. **Predict.** Propose a current held command from one planner guide
   at admission or the stored branch at later decisions. At each node
   enclose one hold and the next observation when required.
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
radii. Take the supremum over the full entry set and interval. Use zero
target terms after an absorbing stop. Velocity is continuous at
that stop. Split at any actual velocity jumps.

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
maximum corner radii and $\dot p_T=\Omega=0$ at an absorbing stop.
Any trial rotation gives an upper bound. A common rigid rotation
contributes zero at its own angular rate.

Taking the positive part preserves a Lipschitz bound, as does a
supremum over a family with the same bound. On intervals of certified
zero shortfall use rate zero. Split at velocity jumps and bound all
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
corner radius for body rotation. For braking use the travel and rotation
bounds below. A domain and $U$ supplied as assumptions make this a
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

### A Strict Feedback Advantage in Straight Following

Consider a longitudinal restriction of the bicycle model in Section 1
with known common heading, zero steering, zero lateral
motion and no road load. Both axles share a constant
$\mu\in[0.75,0.90]$. With $g_0=9.81$ in SI units the
static loads sum to $mg_0$, so $\dot V_E=\mu g_0\beta_r$.
Require $V_E>0$ and allow the transitions below.
Let $V_C\in[1.4,1.5]$ be constant, $V_E(0)\in[0.7,2.2]$,
and $q_n(0)\ge D+1.2$ for the forward axis and exact
longitudinal supports. These ranges describe a common
initial information state. Use $h=\lambda=0.25$ and
$\eta=1/2$.

No common longitudinal input can maintain clearance
forever. At the same friction and $V_C=1.4$, the two
extreme ego speeds remain $1.5$ apart under every common
input. Positivity of the slower one forces the faster
one to close at more than $0.1$ indefinitely.

Apply zero input for one hold. Initialize
$\hat X_0=(\rho_m,0,0)^\top$ with
$P_0=3\operatorname{diag}(0.01^2,0.8^2,0.001^2)$.
Indeed $|v_n|\le0.8$ initially, and $a_C=0$.
The position error is covered by the first radar fix.
Take exact IMU readings, radar error at most $0.01$ and
$\tau_0=1$. There are no process channels on this
hold. Use $\alpha=\gamma=1/2$ and the first transition
from $W_0=P_0^{-1}$, so $\tau^-=1$. Substitution of
$M=2T(h)P_0T(h)^\top$ and $\mathcal R=0.0002$ gives

$$
 \begin{aligned}
 \ell_\eta&=(0.5,0.375,0.09375),\\
 \sqrt{\Pi_{22}}&\simeq0.11295<0.113,\\
 \sqrt{\ell_\eta\Pi\ell_\eta^\top}&\simeq0.04629<0.047.
 \end{aligned}
$$

Since $P_1\preceq\Pi$, every compatible reading gives
$|v_{n,1}-\hat v_{n,1}|\le0.12$. Select one hold by

$$
 \beta_r=\begin{cases}
 0 & \hat v_{n,1}\ge0.22,\\
 -0.45 & \hat v_{n,1}<0.22 .
 \end{cases}
\tag{18}
$$

Here $\hat v_{n,1}=\sqrt S K_2 x$, so a single innovation
threshold implements the rule. In the first branch
$v_{n,1}\ge0.10$. In the second, $v_{n,1}<0.34$ gives
$V_E>1.06$ before braking. The speed loss
$0.45\mu g_0h$ lies in $[0.8277,0.9933]$ with outward
rounding. Thus $0<V_E^+\le1.3723<1.4$.
In either branch the relative speed is nonnegative
thereafter under zero input. This supplies the neutral
certificate with ego projection slope $1.4$.

To see the interval cover directly, let
$y=\sqrt S K_2 x$ and
$w(x)=\sqrt{\Pi_{22}\max\{\eta_0,1-x^2\}}$.
Coasting suffices for $y-w(x)\ge0$. Braking suffices
for $y+w(x)\le0.4$, since then $V_E\ge1$ before braking.
These opposite velocity tests cover the disk because
$2w(x)<0.4$. The threshold $0.22$ lies in the overlap
even at maximum width. The remaining tests below use
the physical prior over compatible histories.

During the two holds $v_n\ge-0.8$, so $q_n\ge D+0.8$.
At the feedback decision $q_n\ge D+1$, $z_n\ge D+0.8$
and $\ell_\eta X_n\ge D/2+0.2$. By (3d.1)
with exact heading, $b_1(\ell_\eta)>D/2+0.106$.
For both actions $M_E\le0$, $D_C=0$ and $\ddot q_n\ge0$,
so the intersample acceleration bound is zero. Thus (3e) holds with
$z_r=D$ and $d_i=0$. All handoff histories belong to
$\mathcal B_1$, and a closing history cannot enter
$\mathcal B_0$ immediately. This strict inclusion uses
the stated speed-independent longitudinal force and
positive-speed constraint. The impossibility proof does
not extend to speed-dependent brake attenuation, rolling
resistance or a model permitting rest.

#### Effect of the Innovation on the Radius

Keep the same physical prior and actions. Set the radar
bound and initial position radius to $\epsilon=0.0188$ m,
$\eta_0=0.01$ and $(\alpha_0,\gamma_0)=(0.63,0.37)$
for the first transition. Write $B=T(h)P_0T(h)^\top$
locally and $(u,v,w_0)=(B_{11},B_{12},B_{22})$.
Use $M=B/\alpha_0$, $S=M_{11}+\epsilon^2/\gamma_0$ and

$$
\begin{gathered}
 a=M_{21}/\sqrt S,\qquad \sigma=\sqrt{M_{22}-a^2},\\
 w(x)=\sigma\sqrt{\max\{\eta_0,1-x^2\}} .
\end{gathered}
$$

The maximum speed loss is $0.9932625$ m/s. Set
$2c=1.4-0.9932625=0.4067375$ and $x_*=c/a$.
Coast if $ax\ge c$ and brake otherwise.
The sufficient tests are $ax-w(x)\ge0$ for coasting
and $ax+w(x)<2c$ for braking. The strict sign ensures
positive ego speed. Their better margin is

$$
 m(x)=c+|ax-c|-w(x).
$$

Direct substitution, with bounds rounded outward, gives

$$
\begin{aligned}
 1.733777&<a<1.733778,\\
 0.204049&<\sigma<0.204050,\\
 0.117298&<x_*<0.117299,\\
 0.2026404&<w(x_*)<0.2026405.
\end{aligned}
$$

For $x<0$, $m(x)\ge2c-\sigma>m(x_*)$.
On $[0,x_*]$ the floor is inactive and
$\sigma x_*/\sqrt{1-x_*^2}<a$, so $m$ decreases.
For $x\ge x_*$ the radius is nonincreasing and $m$
increases. Hence the entire disk has margin

$$
 \min_{[-1,1]}m=c-w(x_*)>0.000728\ {\rm m/s}.
$$

Both actions pass at the switch. A closed interval test
can reserve $0.00072$ m/s on the strict braking side.
The physical approach bound still holds, and
$\sqrt{\ell_\eta\Pi\ell_\eta^\top}<0.086638$ leaves
more than $0.02672$ m in the moment guard.

Now allow any real fixed gain $k$ for the speed
correction $k\nu_n$, where $\nu_n$ is the longitudinal
innovation. Require a single radius over the entire
initial error ellipsoid and the measurement error disk.
The two errors can attain their supports with aligned
signs in this product set. The smallest uniform radius is

$$
 R(k)=\sqrt{w_0-2vk+uk^2}+\epsilon|k| .
$$

Here $uw_0>v^2$, $u>\epsilon^2$ and $v>\epsilon\sqrt{w_0}$.
The first term is strictly convex. The right derivative
at zero is negative. Setting the derivative to zero on
the positive half-line gives

$$
 \begin{aligned}
 k_*&=\big(v-\epsilon\sqrt{(uw_0-v^2)/(u-\epsilon^2)}\big)/u,\\
 R(k_*)&=\frac{\epsilon v+\sqrt{(u-\epsilon^2)(uw_0-v^2)}}{u}\\
 &>0.204030>c .
 \end{aligned}
$$

Thus for any uniform radius $R\ge R(k)$ the coast and
brake tests require $k\nu_n\ge R$ and $k\nu_n<2c-R$,
respectively. Their gap contains a reachable observation
for every gain. With exact fixes, $v_n$ can vary from
zero to $0.8$ and $\nu_n=hv_n$. At zero, coasting fails.
At $0.8$, coverage gives $k\nu_n+R\ge0.8>2c$, so braking
fails. If either endpoint is uncovered we are done.
Otherwise continuity forces $k\nu_n=c$ in between,
where both tests fail. This comparison concerns the two
specified tests and the same product cover. Tighter
physical priors or other decision rules may change it.

#### Transition From a Broad Velocity Prior

For the same unforced chain with radar radius $\epsilon$,
the equality in the metric LMI reduces to

$$
 W_{k+1}=\alpha_k T^{-\top}W_kT^{-1}
             +\gamma_k H_o^\top H_o/\epsilon^2.
$$

Use $\alpha_k=\gamma_k=1/2$ except for the first
transition in the coupled example at $0.0188$ m.
Direct substitution gives the steady solution

$$
 P_\infty=\epsilon^2\begin{bmatrix}
 1.75&4.5&4\\4.5&33&40\\4&40&64
 \end{bmatrix},\quad K=(0.875,2.25,2)^\top .
$$

For $\epsilon=0.01757$ m and initial position radius
$\epsilon$, covering $P_0$ by scaling this fixed shape
requires $\tau_0>1167$. The first worst-case speed
radius $\sqrt{(1+\tau_0)(P_\infty)_{22}/2}$ exceeds
$2.43$ m/s. Starting at $W_0=P_0^{-1}$ gives a first
radius below $0.198$ m/s. For all three radar radii in
this example, ten substitutions give
$W_{10}^{-1}\preceq1.05P_\infty$. For $\epsilon$ equal to
$0.01$, $0.01757$ and $0.0188$ m, respectively, the
largest generalized eigenvalues of $(W_{10}^{-1},P_\infty)$
are below $1.045$, $1.041$ and $1.046$. One may therefore switch
to the enlarged invariant shape at frame ten, using
its recomputed gain thereafter.

#### Handoff depth for the same initial family

With the neutral seed $m=0$, the two action examples give
a strict depth comparison for this initial information
state. Take $M=0$ for the lower acceleration test.
The initial position and $z_n$ exceed $D$ for all
compatible states. In the first coast hold,
$\sqrt{\ell_\eta P_0\ell_\eta^\top}<0.520$ m. Hence

$$
 b_0(\ell_\eta)\ge D/2+(1.2-0.0188)/2-0.520>D/2 .
$$

Here $D_C=M_E=0$. The first hold therefore satisfies
(6g) with zero loss. The observation then
selects the second action as proved above. With at most
one hold, every branch must instead use zero input
thereafter. This would give a common longitudinal
sequence, already ruled out by the speed argument for
any finite loss. Thus

$$
 \Delta_1^\star(\mathcal I_0)=+\infty,\qquad
 \Delta_N^\star(\mathcal I_0)=0\quad(N\ge2).
$$
