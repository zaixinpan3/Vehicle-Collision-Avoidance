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

## 2. Admission positions and parallel motion estimation

Fix the ego frame at admission. Each historical observation and
each forecast corner difference then involves the same translation.
The baseline filters measurements in parallel, bounds three error
norms and intersects position disks within each motion cell.
The same translation enters a continuous distance dual. A single
query needs at most two disks, even when future queries require
the full history. Section 7 gives optional analytical comparisons.
The sampled estimator still uses point velocity for transport.
The disk certificate can be evaluated independently. Its integration
with the parallel observer and online search remains unvalidated.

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

### Two immutable positions in their own frames

Set $p_0=p_E(a)$, $R_0=R_E(a)$ and $x=R_0^\top(p_T(a)-p_0)$.
For $i=E,T$, let $d_i(t)=R_0^\top(p_i(t)-p_i(a))$ and
$Q_i(t)=R_0^\top R_i(t)$. Write $\Delta=d_E-d_T$. The inertial
ego position and frozen relative position satisfy

$$
\begin{aligned}
 p_E&=p_0+R_0 d_E,\qquad p_T=p_0+R_0(x+d_T),\\
 R_0^\top(p_T-p_E)&=x-\Delta,\qquad \rho=Q_E^\top(x-\Delta).
\end{aligned}
\tag{2a}
$$

Write $\vartheta$ for all initial variables except $p_0,x$,
including $R_0$, body velocities and headings, persistent physical
parameters, actuator memory, sensor biases and stop mode. Different
labels may have different frames. Use one fixed frame per physical
history. For prescribed commands, $\dot d_E=Q_E v$ and
$\dot Q_E=rJQ_E$. With $\tau=t-a$, $d(a)=R_0^\top e(\gamma(a))$,
$s=\int_0^\tau[V(a)+A u]_+\,du$ for a moving admission and
$\theta=\kappa s/2$, integrating the course by arc length gives

$$
 d_T=s\operatorname{sinc}(\theta)R(\theta)d(a),\qquad Q_T=R(2\theta)Q_T(a).
$$

For positive speed throughout, $s=V(a)\tau+A\tau^2/2$.
Use $s=0$ for an initially absorbed target and keep its pose.
Use this same flow for past and future times. The displacements
and rotations are independent of $p_0,x$ at fixed $\vartheta$.
Any dependence of a path constraint on absolute position remains
a separate test. Define $\chi=(\vartheta,p_0)$ when taking sections in $x$.

The compensated GNSS and radar measurements give

$$
 |p_0-(p_m-R_0d_E)|\le\epsilon_p,\qquad
 |x-(\Delta+Q_E\rho_m)|\le\epsilon_\rho .
$$

The first disk is in inertial axes, the second in the admission
ego frame. Keep the full joint error test with the same bias values
and generating input. The acceleration and gyro also restrict motion
directly. A product of marginal disks can lose correlations.

Let $\mathcal C_{\rm pr}(\chi)$ be the section of the admission prior at
$\chi$. For each observation time $\tau$, let $\mathcal C_\tau(\chi)$
consist of the positions $x$ whose joint sensor residual lies in
$\mathcal N$. Use the input that generated each observation and the same
biases throughout. For example, $|n_\rho|\le\epsilon$ implies
$|x-(\Delta+Q_E(y_\rho-\eta_\rho))|\le\epsilon$.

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
Valid observer bounds are consequences of this exact history.
Their role is to recover restrictions lost during finite enclosure.
Retaining every exact constraint would make the filter rows
redundant for determining the posterior.

### Parallel filters driven by measurements

We use a multistage observer as in the NRMM setting of
[Sharma, Alai and Rajamani](https://doi.org/10.1016/j.trc.2025.105411).
The conditional readouts separate filtering from the physical
query, a distinction also used in
[Zhang's adaptive observer](https://doi.org/10.1109/9.989154).
Here the body acceleration $a_E=\nabla_r v$ permits an exact
translation of the stages. Consider the ideal recursion
$\nabla_r z_j=\lambda(z_{j-1}-z_j)-v$. For
$q_j=z_j+c_j v/\lambda$, $c_0=0$, differentiating gives

$$
 \nabla_r q_j=\lambda(q_{j-1}-q_j)
 +(c_j-c_{j-1}-1)v+c_j a_E/\lambda .
$$

Eliminating velocity uniquely gives $c_j=j$ in this class. Use
positive bandwidths $\lambda_E,\lambda_T$ and the measured recursions

$$
\begin{aligned}
 \dot\pi_j&=\lambda_E(\pi_{j-1}-\pi_j),&
 \pi_0&=p_m,\qquad j=1,2,\\
 \nabla_{r_m}q_j^i&=\lambda_i(q_{j-1}^i-q_j^i)+j a_m/\lambda_i,&
 q_0^E&=0,\quad q_0^T=\rho_m .
\end{aligned}
$$

There are two ego and four target stages in the second equation.
The superscript $T$ denotes the target chain. The unindexed $q$
in (2) remains the physical target velocity. All eight planar
states share one causal compensation of the measured signals.
No chain requires an estimated heading or velocity. Query all
stages with the same candidate body velocity,

$$
 z_j^i(v)=q_j^i-jv/\lambda_i .
$$

Write $\operatorname{col}$ for vertical stacking, $e_j$ for coordinate
columns, $N_n$ for the upper shift and $L_n=N_n^\top-I_n$.
Scalar matrices mix planar rows by tensoring with $I_2$ and commute
with a common planar map on the rows.

### Ego pose and velocity compatibility

Define the ego rows and their joint constraint by

$$
 e_j^E=z_j^E(v)+R_E^\top(p_E-\pi_j),\qquad
 U_E=\operatorname{col}(e_1^E,e_2^E-2e_1^E),\qquad \|U_E\|\le R_2 .
$$

The second component eliminates $v$. To verify the metric, take
$\eta_0=a_m/\lambda_E^2$ and
$\nabla_{r_m}\eta_j=\lambda_E(\eta_{j-1}-\eta_j)$ for $j=1,2$.
These auxiliary stages are used only for this identity. With
matching initialization, $q_1^E=\eta_1$ and $q_2^E=2\eta_1+\eta_2$.
Put $b=\operatorname{col}(2\pi_1-\pi_2,\pi_1-\pi_2)$,
$m_E=\operatorname{col}(\eta_2,\eta_1+\eta_2)$ and
$X_E=\operatorname{col}(p_E,R_Ev/\lambda_E)$. Direct substitution gives

$$
 R_E^\top T_2(b+R_E m_E-X_E)=\operatorname{col}(e_2^E-2e_1^E,e_1^E),
 \qquad T_2=\begin{bmatrix}1&0\\-1&1\end{bmatrix}.
$$

Thus $U_E$ retains the entire weighted error norm. Propagate the
heading set with the gyro and physical dynamics. At the input
that generated the observation impose

$$
 |a_m-\mathcal A(v,r,u)|\le\epsilon_a,\qquad
 \mathcal A(v,r,u)=(R(\delta)F_f+F_r-F_d(v_x)e_x)/m .
$$

This marginal test accompanies the full sensor residual for the
same parameters and biases. For ideal straight cruise with
$r=\delta=0$, $v_x>0$ and positive lateral stiffness and capacity
at both axles, each lateral force opposes nonzero $v_y$. Thus
$a_{E,y}=0$ forces $v_y=0$. If $e_1^E=q_1^E=0$ then
$R_E e_x=(p_E-\pi_1)/|p_E-\pi_1|$. Instantaneous zero acceleration
does not imply $q_1^E=0$. Keep the measured stage and all compatible
headings in every maneuver, including a full circle when unresolved.

### Target motion in a turning frame

Let $d_I=e(\gamma)$ and $d=d_B=R_E^\top d_I$ on moving arcs. Constant curvature
gives $\dot d_I=\kappa J\dot p_T$. Hence $d_I-\kappa Jp_T$ is
constant. For $\kappa\ne0$ it equals $-\kappa J$ times the fixed
turn center $p_T+Jd_I/\kappa$. For straight motion it is simply
the course. Express the same identity relative to the moving ego origin,

$$
 c=d-\kappa J\rho,\qquad \nabla_r c=\kappa Jv .
$$

Indeed $R_E c=d_I-\kappa Jp_T+\kappa Jp_E$. The cancellation
uses no division by speed or curvature. Use $\lambda=\lambda_T$,
$U=V/\lambda$, $a_*=A/\lambda^2$, $\omega=\kappa U$ and
$\xi=\kappa a_*$. This use of $\xi$ is local to estimation.
For $j\ge1$ write $z_j=z_j^T(v)$. In the following residual alone
set $z_0=\rho=Q_E^\top(x-\Delta)$ from the physical candidate.
The measured input to the first target filter remains $\rho_m$.

$$
\begin{aligned}
 e_j^T={}&z_{j-1}-z_j-(U-ja_*)d\\
         &-\kappa J\big[U(z_j-\rho)-ja_*(z_{j+1}-\rho)\big],
          \qquad j=1,2,3 .
\end{aligned}
\tag{2c}
$$

The target superscript here corresponds to $C$ in the manuscript.
With $c=d-\kappa J\rho$ this equals
$z_{j-1}-z_j-J(\omega z_j-j\xi z_{j+1})-(U-ja_*)c$.
It uses four measured stages. Its historical derivation is in
Section 7. No preliminary turn fit is needed. Stack these errors
in $E$ and put

$$
\begin{aligned}
 B_j&=I_2+j[\omega-(j+1)\xi]J,\\
 Y_j(q^T)&=\mathbf1_{\{j>1\}}q_{j-1}^T-q_j^T-J(\omega q_j^T-j\xi q_{j+1}^T).
\end{aligned}
$$

Write $B,Y(q^T)$ for the respective stacks.

### Direct sensor forcing and nested bounds

Set $e_p=p_m-p_E$, $e_a=a_m-a_E$, $e_r=r_m-r$. Along a compatible
physical history, $\nabla_r q_j^i=\nabla_{r_m}q_j^i-e_r Jq_j^i$.
Use $z_0^E=0$ and $z_0^T=\rho_m$ to
differentiate the measured stages. Subtracting $j a_E/\lambda_i$ gives

$$
 \nabla_r z_j^i(v)=\lambda_i(z_{j-1}^i-z_j^i)-v
             +j e_a/\lambda_i-e_rJq_j^i .
$$

The ego origin derivative cancels $-v$. The GNSS error enters only
the first raw row as $-\lambda_E R_E^\top e_p$. Subtracting twice
that row from the second cancels the second acceleration term, so

$$
 \nabla_r U_E=\lambda_E L_2 U_E
 +\lambda_E\binom{-1}{2}R_E^\top e_p
 +\binom{1}{0}e_a/\lambda_E-e_rJ q_E',\qquad
 q_E'=\operatorname{col}(q_1^E,q_2^E-2q_1^E).
$$

For the target write $G=\operatorname{col}(-I_2-\omega J,I_2,0)$.
Differentiating the conditional rows yields

$$
 \nabla_r E=\lambda L_3 E+\lambda G e_\rho-B e_a/\lambda-e_r JY(q^T).
$$

Indeed $\dot\omega=\lambda\xi$ changes the coefficient $j\xi$
to $(j-1)\xi$ in the preceding row. Use
$\nabla_r((U-ja_*)c)=\lambda a_*c+(\omega-j\xi)Jv$ and
$\nabla_r\rho=\lambda U d-v$. Substitution into (2c)
cancels the physical inputs. The first column acting on the measured
radar error is $G$. The linear map $Y$ sends $(j e_a)_j$ to
$-B e_a$ and commutes with $J$, which gives the measured gyro lever.

Put $U_2=U_E$ and $U_d=\mathsf D_d E$ for $d=12,3$ with

$$
 \mathsf D_{12}=[I_2\;\;0],\qquad
 \mathsf D_3=\begin{bmatrix}-1&2&-1\\2&-1&0\\-1&0&0\end{bmatrix}.
$$

Here $\mathsf D_{12}$ selects the first two planar rows. They close
under $L_2$, while
$\mathsf D_3 L_3\mathsf D_3^{-1}=L_3^\top$. The symmetric part of
either orientation of $L_n$ has sine eigenvectors with eigenvalues
$-1+\cos(j\pi/(n+1))$, $1\le j\le n$. The frame term is skew.
For each $i=2,12,3$ we thus have
$D^+\|U_i\|\le-\alpha_i\|U_i\|+\bar d_i$ for continuous forcing
bounds (use the almost-everywhere comparison for measurable inputs),
where

$$
\begin{aligned}
 (\alpha_2,\alpha_{12},\alpha_3)&=(\lambda_E/2,\lambda_T/2,\lambda_T(1-1/\sqrt2)),\\
 \bar d_2&=[\sqrt5\lambda_E\epsilon_p+\epsilon_a/\lambda_E+\epsilon_r\|q_E'\|],\\
 \bar d_d&=[\lambda\|\mathsf D_dG\|_2\epsilon_\rho+
 \|\mathsf D_dB\|_2\epsilon_a/\lambda+\epsilon_r\|\mathsf D_d Y(q^T)\|],\quad d=12,3.
\end{aligned}
$$

Brackets enclose the expression over the incoming cell and propagation
interval. No statistical independence is needed. Every planar block
$aI_2+bJ$ has Gram matrix $(a^2+b^2)I_2$. Summing over rows gives

$$
\begin{aligned}
 \|\mathsf D_{12}G\|_2^2&=2+\omega^2,&
 \|\mathsf D_3 G\|_2^2&=19+6\omega^2,\\
 \|\mathsf D_{12}B\|_2^2&=2+(\omega-2\xi)^2+4(\omega-3\xi)^2,&
 \|\mathsf D_3B\|_2^2&=2+(\omega-2\xi)^2+8\xi^2 .
\end{aligned}
$$

Given a covering initial radius, integrating the comparison on a
continuous branch gives the input-to-state bound

$$
 \|U_i(t)\|\le R_i(t)=e^{-\alpha_i(t-t_0)}R_i(t_0)
 +\int_{t_0}^t e^{-\alpha_i(t-\tau)}\bar d_i(\tau)\,d\tau .
$$

### Absorbing stop

The pose, velocity and measured stages are continuous at a braking
stop. Use $U=0$ on both sides and set $a_*=0$ on the absorbed side
of (2c). Subtract the incoming row at $V=0$ to get

$$
 E^+=E^-+J_s,\qquad (J_s)_j=-j a_*^-
       [d+\kappa J(z_{j+1}-\rho)],\qquad
 R_3^+=R_3^-+\|\mathsf D_3 J_s\| .
$$

Enclose this increment over every possible stop in the cell. The
stopped rows reduce to $z_{j-1}-z_j$ with physical $z_0=\rho$.
Since $\nabla_r\rho=-v$, the same full comparison applies with
$\omega=\xi=0$. Retire the moving pair test on that branch.
Keep the reached pose, labels and all unresolved stop times.
This change of readout needs no reset of the measured stages.

## 3. Position disks and nested information

### One calculation for the two positions

At fixed $\vartheta$, use (2a) in the residuals. The ego rows
are affine in $p_0$ and the target rows in $x$. Before weighting
their coefficients are

$$
 \partial_{p_0}e_j^E=R_E^\top,\qquad
 \partial_x e_j^T=(\mathbf1_{\{j=1\}}I_2+(\omega-j\xi)J)Q_E^\top .
\tag{3}
$$

Write each weighted stack as $A_y y+b_y$ with $y=p_0$ or $x$.
Obtain $b_y$ by evaluating at zero, holding motion and filters fixed.
The ego coefficients are $R_E^\top,-R_E^\top$. For the full target
stack the three coefficients before the common right factor $Q_E^\top$
are $-I_2,2I_2+\omega J,-I_2-(\omega-\xi)J$. The first pair uses
the first two unweighted rows in (3). Since each block is a linear
combination of $I_2,J$, $A_y^\top A_y=m_i I_2$ with

$$
 m_2=2,\qquad m_{12}=1+(\omega-\xi)^2+(\omega-2\xi)^2,\qquad
 m_3=6+\omega^2+(\omega-\xi)^2 .
\tag{3a}
$$

At $c_y=-A_y^\top b_y/m_i$ the residual is orthogonal to
the columns of $A_y$. Consequently

$$
 \|U_i\|^2=m_i|y-c_y|^2+\|A_y c_y+b_y\|^2,\qquad
 \|U_i\|\le R_i\ \Longleftrightarrow\
 |y-c_y|^2\le r_y^2=\frac{R_i^2-\|A_y c_y+b_y\|^2}{m_i}.
\tag{3b}
$$

Negative $r_y^2$ excludes this hypothesis, and zero gives a singleton.
Together with the two sensor disks, this gives two disks for $p_0$
and three for $x$ on a moving label. The full stopped row uses
$m_3=6$. The reduction is exact at the same candidate $v$ and
motion. Keep the physical, joint sensor and label restrictions.

### Intersection in the admission frame

For each cell $j$ and $y=p_0,x$ retain a separate family of necessary
disks in the coordinates of (2a). Keep the prior and all joint tests.
For a new disk with center $c_y$ and radius $r_y$ depending on the
motion, choose $|c_y-\hat c|\le e$ and $r_y\le\bar r$ over every
surviving member of the cell. The triangle inequality gives the update

$$
 \boxed{P_j^{y,+}=P_j^{y,-}\cap\mathcal B(\hat c,\bar r+e)
                       \subseteq P_j^{y,-}.}
\tag{3c}
$$

Here $P_j^y$ is the intersection of the retained disks, initially
the whole plane unless the prior supplies disks. Use outward bounds.
An unresolved test leaves the cell unchanged. Prove emptiness over
the whole cell before pruning. Children inherit the restrictions in
the same frame. Keep incompatible histories as alternatives.

Storage may grow with the number of updates. A disk can be dropped
if the other retained constraints imply it, for example when another
retained disk lies inside it. The two-disk result in Section 4 is
local to a clearance query and gives no general history bound.

### A causal comparison on one observation interval

Use locally finite decision times with $t_0=a$. Motion, observer error
and clearance are bounded over continuous time. Cover a compact
admission prior by finitely many labelled cells. Each cell retains
a joint enclosure of motion, $R_0$, current displacements, actuator
memory, persistent parameters and biases, the immutable admission
data and the two disk families. Carry $R_2,R_3$ and $R_{12}$ on
moving branches. Keep $R_2,R_3$ at rest. The center of a cell
cannot stand for every member.

Initialize the shared stages from known data, for example
$\pi_j=p_m$, $q_j^E=0$, $q_j^T=\rho_m$. Enclose residual bias
errors in each cell. Evaluate $[\|U_i\|]$ over the entire prior,
including the candidate velocity offsets, to initialize $R_i$
for $i=2,3$ and also $12$ on moving branches. At admission
apply the tests below with $R_i^-=R_i$ and the stopped query
for any initially absorbed member. The initial heading set can
be the whole circle.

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
Use the direct sensor bounds in Section 2, enclosing $q_E'$,
$Y(q^T)$ and the gain matrices over this whole interval.
For a fixed measured stack these forcing norms are convex in
$(\omega,\xi)$ because each argument is affine. A common bound
over a parameter box can therefore use its vertices provided
variation of the measured stack is also covered. With a constant
upper bound $\bar d_i$ on each forcing, use

$$
 P_i(s)=e^{-\alpha_i s}R_i+(1-e^{-\alpha_i s})\bar d_i/\alpha_i,
 \qquad 0\le s\le\delta,\quad i=2,12,3 .
 \tag{3d}
$$

Use $R_2^-=P_2(\delta)$ for both modes and
$R_{12}^-=P_{12}(\delta)$ for members still moving. Neither target radius requires an ego velocity point
estimate. For $P_3$ include all possible forcing before and
after a stop. Apply the pair test only to the moving part or
retain the union when modes cannot be separated.

If a member can stop in this interval set
$J_*=[\|\mathsf D_3 J_s\|]$ over possible jumps, otherwise set
$J_*=0$. A uniform endpoint radius is

$$
 R_3^-=P_3(\delta)+J_* .
\tag{3e}
$$

There is at most one stop jump per physical history. The
increment enters the comparison multiplied by a factor at most
one. Adding its full bound therefore covers all stop times,
including a jump at the endpoint. Here $R_i^-$ denotes the
radius before conditioning.

### The first prediction is the next prior

Write $F$ for the union of the retained cells. Include the admission
variables in the state, transported unchanged, and interpret each cell
at its current time by (2a). The accepted plan already provides
a cover $D_1$ of the successors $\Phi_\delta^u(F)$ under its
first segment. After earlier updates a fresh propagation
$D_{\rm in}$ from the current cell may be
tighter. Keep both in the update

$$
\begin{aligned}
 \Phi_\delta^u(F)&\subseteq D_1\cap D_{\rm in},\\
 F^+&=D_1\cap D_{\rm in}\cap C_{\rm sens}\cap C_E\cap C_T
             \subseteq D_1 .
\end{aligned}
\tag{3f}
$$

Here and below take intersections within matching labels and the
union over alternatives. The last three factors are valid
outer tests for the sensors and the ego and target rows. At
admission use the prior in place of both predictions.

1. Test the joint measurements, force balance and input transition
   at the same body velocity and persistent biases. Use the
   propagated gyro and heading set. Keep unresolved alternatives.
2. Convert each sensor or observer disk to (3c) with incoming radii.
   Keep constraints on $p_0$ separate from constraints on $x$.
   Retain joint state restrictions and both predictions explicitly.
   Shrinking the position sets alone need not constrain the
   other coordinates of the next entry set.
3. After the cuts, tighten each applicable radius by

$$
 R_i^+=\min(R_i^-,[\|U_i\|]_{\rm retained}).
\tag{3g}
$$

Both arguments independently bound every compatible error.

These operations use outward enclosures. An undecided inequality
leaves its input cell intact. For example, on a smooth flow slice
of length $s$ starting in $Y$, a box $D$ with $Y+[0,s]f(D,u)\subset\operatorname{int}D$
encloses the path by first exit, and $Y+s f(D,u)$ encloses the endpoint.
Use the input range on the slice. The same argument applies to the
measured filters with bounded driving data. Failure to enclose a flow
cannot exclude a motion. Use an existing valid cover or report loss
of the bound. An empty family signals inconsistency.

**Theorem (Coupled observer error and joint coverage).** Denote (2b)
by $\Theta_t^{\rm ex}$. Assume covering initial cells and radii, valid
dynamics and sensor bounds, outward enclosures and the first inclusion
in (3f). Each compatible history has a retained cell with
$\|U_i\|\le R_i$ for all applicable stacks, with the same
physical velocity, motion history and pair of admission positions.
In particular,

$$
 z_{\rm true}(t+\delta)\in\Theta_{t+\delta}^{\rm ex}\subseteq F^+\subseteq D_1 .
\tag{3h}
$$

**Proof.** Follow one compatible history from its covering prior.
The incoming sensor and stage enclosures bound the direct forcing
in (3d). Equation (3e) covers a possible stop. Hence the two
positions satisfy all inherited and new disks.
The update (3c) preserves those positions. Its biases and motion
pass the joint sensor test and both predictions cover its current
state. Equation (3g) closes the induction. The final inclusion
uses the full intersection (3f). $\square$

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

### One dual for position uncertainty and footprint geometry

Fix $\chi$, the common input and the prediction time $t+h$. In the
admission frame the footprints are $d_E+Q_EB_E$ and $x+d_T+Q_TB_T$.
They meet exactly when $x$ belongs to

$$
 Z_\chi=\Delta+(Q_E B_E\oplus(-Q_T B_T)),\qquad
 h_{Z_\chi}(n)=n^\top\Delta+h_{B_E}(Q_E^\top n)+h_{B_T}(-Q_T^\top n).
$$

A centered rectangle with half-length $l$ and half-width $w$
has support $h_B(n)=l|n_1|+w|n_2|$. For
$\ell_n(x)=n^\top x-h_{Z_\chi}(n)$, rotating (5) gives
$g=\max_{|n|=1}\ell_n(x)$. The unit normal is the
distance dual variable. Each rectangle support is exact.

Let $P=P_j^x=\bigcap_{k=1}^N\mathcal B(c_k,r_k)$ be nonempty
with $N\ge1$. For weights $w_k\ge0$, $\sum w_k=1$, set

$$
 c_w=\sum_k w_k c_k,\qquad
 r_w^2=\sum_k w_k(r_k^2-|c_k-c_w|^2).
$$

Completing the square a second time gives

$$
 |x-c_w|^2-r_w^2=\sum_k w_k(|x-c_k|^2-r_k^2)\le0
 \qquad (x\in P).
$$

Thus $r_w^2\ge0$ and one weighted disk covers the intersection.
For a cell-wide upper support $\bar H_j(h,n)\ge h_{Z_\chi}(n)$
and a witness $\zeta=(w,n)$ with $|n|=1$, use

$$
 \boxed{g_j(h,\zeta)=n^\top c_w-r_w-\bar H_j(h,n),\qquad
 \min_j g_j(h,\zeta_j)\le\inf_{z\in F} g(\Phi_h^u(z))\le G_t(h;u).}
$$

Indeed every member of cell $j$ has $n^\top x\ge n^\top c_w-r_w$.
Enclose displacement and orientation over that entire cell. Separate
bounds on position and motion can cost clearance. One common input
serves every cell. The witnesses may differ between cells. A cell
without a bounded disk needs another valid enclosure before using
this certificate. With more disks and unchanged forecast, extending
old weights by zeros reproduces the old bound.

### Conditional signed clearance

Put $Z=Z_\chi$.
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

**Lemma (Two disks for a continuous dual).** Let $\mathcal H$ be a compact
convex collision polygon and write $g_{\mathcal H}(c)=\max_{|n|=1}
(n^\top c-h_{\mathcal H}(n))$. For the finite nonempty disk intersection above,

$$
 \boxed{S_{\mathcal H}(P)=\max_{w}\{g_{\mathcal H}(c_w)-r_w\}
 =\max_{i,j,\,0\le t\le1}\{g_{\mathcal H}(c_t)-r_t\},}
\tag{6c}
$$

where $c_t=(1-t)c_i+tc_j$ and
$r_t^2=(1-t)r_i^2+tr_j^2-t(1-t)|c_i-c_j|^2$.
All weights are on the simplex. A single disk suffices when $i=j$.

**Proof.** Fix a unit $n$ and put $a=\min_P n^\top x$. For
$b<a$ the disks and $n^\top x\le b$ have empty intersection.
Planar Helly leaves that half-plane and at most two disks. A pair
recurs along a sequence $b\uparrow a$, hence has minimum $a$.
For a pair with interior, minimize $n^\top x$ at $p$ over that
pair. A strictly feasible point exists, so the normal cone rule
gives $n=\sum_k \mu_k(c_k-p)$ with $\mu_k\ge0$ supported on
active disks. Indeed, if $-n$ were outside the cone of active
outward radii, separation would give a descent direction nonpositive
on those radii. Adding a small direction toward the interior makes
all active derivatives strictly negative, contradicting minimality.
Set $w_k=\mu_k/\sum\mu_k$. Then $c_w-p=n/\sum\mu_k$ and the
weighted identity gives $r_w=|c_w-p|$. Thus $n^\top c_w-r_w=a$.
For a point disk take it alone. For external tangency take
$t=r_i/(r_i+r_j)$, giving the contact point and zero radius.
These cases exhaust nonempty pairs. Maximizing over $n$ proves
(6c) since every weighted disk contains $P$. $\square$

The same identity provides a redundancy test. If
$|c_w-c_k|+r_w\le r_k$ with $w_k=0$, the other disks imply disk
$k$. Remove disks one at a time using retained constraints only.
In (6c) strict separation gives the exact worst signed clearance
for $P$ against $\mathcal H$. In overlap use (6b) for that value.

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

**Two endpoint values per segment.** For each cell $j$ of
$D_i$ choose a single $\zeta_{ij}=(w_{ij},n_{ij})$ and use
$g_{ij,m}(\zeta_{ij})$ at both endpoints $m=0,1$. If $\mathcal H_m$ encloses
all endpoint collision polygons and $\bar H_j=h_{\mathcal H_m}$ there, then

$$
 \mathcal H=\operatorname{conv}(\mathcal H_0\cup\mathcal H_1),\qquad
 \max_\zeta\min_{m=0,1}g_{ij,m}(\zeta)=S_{\mathcal H}(P_j^x).
$$

Indeed $h_{\mathcal H}=\max_m h_{\mathcal H_m}$, so (6c) supplies a common witness.
Any feasible witness suffices. Evaluate its two bounds separately
and compare complete plans by (10e). Maximizing the smaller endpoint
alone need not minimize the certified area.

Require absolutely continuous velocities of the target minus ego
corner differences and a uniform bound $A_{ij}$ on their acceleration
norms almost everywhere. Use (14)–(15) below. With
$\varepsilon_{ij}=A_{ij}\delta_i^2/8$ set

$$
\begin{aligned}
 \xi_{im}&=\max_j[d_*-g_{ij,m}(\zeta_{ij})+\varepsilon_{ij}]_+,\\
 \xi_i(s\delta_i)&=(1-s)\xi_{i0}+s\xi_{i1},\qquad 0\le s\le1,\\
 B_i&=\delta_i(\xi_{i0}+\xi_{i1})/2,\qquad Q_i^{\rm seg}=\max(\xi_{i0},\xi_{i1}).
\end{aligned}
\tag{10c}
$$

The chord argument in Section 6 proves (10b) for clearance.
Taking endpoint maxima before interpolation covers switches of
the worst compatible motion. It can overestimate shortfall.
Only the two scalars are needed to reconstruct the density.
Keep the controls, segment times, entry sets and terminal witness.

**Closed-loop law.** Store the measured filters, labelled cells and
radii, and a certified chain starting at $F\subseteq D_0$. Require
$\sum_i\delta_i=H\le T$ and $D_N\subseteq K_f$ with a common
admissible handoff. For example, Section 6 supplies a sufficient
invariant subset by the rolling inequalities and a lower bound on
(17) for every member. An inconclusive tail bound cannot certify
handoff. Append the invariant self-transition
$K_f\xrightarrow[\delta]{0,\,0}K_f$ for any $\delta>0$.
One may carry a certified invariant subset instead. After handoff
store that membership with the current cells. Intersecting the
cells with this inherited condition needs no new infinite rollout.
Use the full entry sets when certifying new proposals.

Require nonnegative densities and positive segment durations.
With current time and labels understood, define
$\mathcal V_{\rm cert}(F,T)$ as the infimum of the integrated
common density over these chains. For (10c) the area is
$B=\sum_i B_i$ and $Q=\max_i Q_i^{\rm seg}$, counting both bounds
at a shared endpoint. Set $B=Q=0$ for immediate handoff. The chain covers $\Theta_t^{\rm ex}$, so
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

**Second monotonicity.** Combining the suffix inequality with (10)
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

### Four-step predictive safety filter

1. **Filter.** Apply the parallel sensor recursions and bound the
   incoming errors. At admission initialize from the prior.
2. **Intersect.** Test joint motion and sensor constraints, update
   both disk intersections by (3c) and use (3f) within each label.
3. **Certify.** Use a single planner-generated reference at admission
   and prefer the stored remainder at subsequent updates. For a fixed
   interpolation matrix $M$ on each grid propose held commands
   $U=U_{\rm ref}+M\Delta u$ by nonlinear search. Share the same
   corrections across all motion cells. Check the full dynamics,
   actuators, physical transitions, (10a)–(10c) and invariant handoff.
   The fixed-cruise tracking reference is independent of this guide.
4. **Select and shift.** Apply (10e), equivalently compare
   $(\mathbf1_{\{Q\ge d_*\}},B,J_{\rm nom})$. Execute the first
   segment, retain the original certified remainder, and use the
   continuation at handoff. Search failures and timeouts leave that
   chain available. Admission still requires a first certificate.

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
section share it. Neither result below guarantees exactness for
an enlarged position set or the two-endpoint
certificate. Let $\widetilde D_t$ use $\widetilde G_t$ in (8)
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
rate bound or attainment. Enlarged sections need not preserve this result. $\square$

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

This evaluates the full unit-circle support expression (5). Keeping only the face projections
can underestimate exterior distance near a corner.

### Clearance over an interval

In the admission frame write
$D_{k\ell}=x-\Delta+Q_Tc_\ell-Q_Ee_k$ for the difference of a
target and an ego corner. Equation (5) gives
$g=\max_{|n|=1}\min_{k,\ell} n^\top D_{k\ell}$.
For each body corner $c$ with angular rate $\Omega$, differentiating
$p+R c$ twice bounds its acceleration by
$|\ddot p|+|c|(|\dot\Omega|+\Omega^2)$. Thus a sufficient $A_{ij}$ is

$$
 \sup\left(|\nabla_r v|+a_E(|\dot r|+r^2)
 +\sqrt{A^2+(\kappa V^2)^2}
 +a_T(|\kappa A|+(\kappa V)^2)\right),
\tag{14}
$$

where $a_E,a_T$ in this section denote corner
radii. Take the supremum over the full cell and interval. Use zero
target terms after an absorbing stop. Velocity is continuous at
that stop. Split at any actual velocity jumps.

For any pair set $f(s)=n_{ij}^\top D_{k\ell}(t_i+s\delta_i)$.
Then $f(s)+A_{ij}\delta_i^2 s(1-s)/2$ is concave since its second
derivative is nonpositive almost everywhere and its derivative
is absolutely continuous. It lies above its endpoint chord. Thus

$$
 f(s)\ge(1-s)g_{ij,0}(\zeta_{ij})+s g_{ij,1}(\zeta_{ij})
       -A_{ij}\delta_i^2/8 .
\tag{15}
$$

The same lower bound holds for the minimum over pairs and therefore
for the signed clearance. Convexity of the positive part bounds
shortfall by the chord of the inflated endpoint shortfalls for the
cell. Maximizing each endpoint over cells proves (10c). Independently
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

## 7. Optional analysis of the shared history

Sections 2–5 only need the physical rows, scalar comparisons and
disk intersections. The following identities explain the stage
count and provide alternative projections for a comparison with
a more elaborate observer. They impose no additional admission test.
Here $g$ is a trigonometric component, distinct from clearance.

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
satisfy the following identity with $E=0$. For $z_j=z_j^T(v)$,
$h_j=g-j\ell$, write

$$
\begin{aligned}
 Y_j(z)&=\mathbf1_{\{j>1\}}z_{j-1}-z_j-kJ(gz_j-j\ell z_{j+1}),\quad j=1,2,3,\\
 Y(z)&=\begin{bmatrix}-1&h_1\\0&h_2\\0&h_3\end{bmatrix}
 \binom{\rho}{P}+E,\qquad E=Y(z)-Y(\mathcal Z).
\end{aligned}
$$

The consecutive offsets contribute $v/\lambda$ to each difference.
The rotated offsets give the remaining term in

$$
 B_j=I_2+j[\omega-(j+1)\xi]J,\qquad
 E_j=Y_j(q^T)+B_j v/\lambda+\mathbf1_{\{j=1\}}\rho-h_jP .
$$

Stack the $B_j$ in $B$ and abbreviate $Y(z)$ by $Y$. The companion
readout follows by changing coordinates,

$$
 S_0=\begin{bmatrix}-1&1&-1\\0&1&-2\\0&1&-3\end{bmatrix},\qquad
 S_0^{-1}=\begin{bmatrix}-1&2&-1\\0&3&-2\\0&1&-1\end{bmatrix},
 \qquad Z=S_0^{-1}Y,\quad E=S_0(Z-X).
$$

Here $E$ is exactly (2c) because $h_jP=(U-ja_*)c$.
In these auxiliary coordinates let $e_T=Z-X$ (a stack, distinct
from the rows $e_j^T$) and define

$$
 T_3=\begin{bmatrix}1&0&0\\-2&1&0\\1&-1&1\end{bmatrix},\qquad
 T_3 e_T=\mathsf D_3 E.
$$

For **measured differences only**, take $z_0=\rho_m$ instead of
the physical $\rho$ used in (2c). Let $\Delta_j=z_j-z_{j+1}$ for $0\le j\le3$. At zero $(\omega,\xi)$
the query $Z^0(v)$ has entries $z_1+2\Delta_1-\Delta_2$,
$3\Delta_1-2\Delta_2$ and $\Delta_1-\Delta_2$.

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

At fixed $v$ and inertial data the query offsets are known, so the
same counts apply to radar history perturbations. With the two GNSS
and two ego stages the alternatives use seven or eight planar states. The first pair alone does not realize all the outputs below.

### Minimum dimension of the conditional filters

Fix the gyro history, present readings, query position and velocity.
Require exact ego rows at two distinct rotations and the three
conditional radar rows for straight motion and a turn with
$\xi\ne0$. Allow independent smooth compactly supported variations
of past GNSS, acceleration and radar readings on an open interval.
Any smooth realization of these vector outputs requires sixteen
real filter states.

Indeed the difference of the two transposed rotations is invertible.
Differencing the ego outputs recovers $p_E-\pi_j$, hence $\pi_j$
and $q_j^E$. Straight radar rows give $-z_1,z_1-z_2,z_2-z_3$.
The turning third row has invertible coefficient $3\xi J$ on $z_4$.
Thus all four $q_j^T$ are recoverable at the fixed velocity.

With initial data fixed, the derivative of the map from the three
input histories to $(\pi,q^E,q^T)$ is block lower triangular.
At physical lag $\tau$, GNSS and radar have respective diagonal
kernels $\lambda_i K_j(\lambda_i\tau)$, with a known rotation for
radar. For the acceleration-to-ego block, exponentiating
$\lambda_E L_2$ gives kernels $1,2+\lambda_E\tau$ multiplied by
$e^{-\lambda_E\tau}/\lambda_E$ and the same rotation. In each
block the scalar polynomials are independent on the perturbation
interval. A linear combination annihilating every test function
would vanish there, and the rotation is invertible. Thus each
diagonal block is onto. Acceleration also affects $q^T$, but radar
can vary that entire stack independently even at equal bandwidths.

Restricting to sixteen perturbations spanning the image gives rank
sixteen. The derivative of the recovered stacks factors through
the filter state, proving the lower bound. The eight planar states
attain it. The result concerns these exact vector queries. It gives
no lower bound for a feasibility flag alone and excludes prediction,
label and radius storage.

### Two complementary motion residuals

Eliminate the same planar vector $P$ in adjacent rows. At fixed
$(v,\phi)$ both tests are affine in the turn parameter,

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

For fixed $(v,\phi)$ with $T\ne0$, resolve $N$ along $T$ and $JT$,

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

Condition on the true $v$. At ideal straight cruise $\Delta_0=\Delta_1=\Delta_2=Z_2^0\ne0$.
At $(\phi,k)=(0,0)$ both residuals have Jacobian $-[Z_2^0\;\;JZ_2^0]$. Hence $T=Z_2^0$ and $S'(0)=-|Z_2^0|$.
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

### Three conditional disks for the same velocity

Hold the other physical variables fixed. With
$t_E=q_1^E+R_E^\top(p_E-\pi_1)$ and $s=e_2^E-2e_1^E$ independent of
$v$, the ego disk is

$$
 \mathcal V_E=\{v: |v-\lambda_E t_E|^2\le\lambda_E^2(R_2^2-|s|^2)\}.
$$

For $d=12,3$ write $U_d=A_d v+C_d$ with
$A_d=\mathsf D_d B/\lambda$ and
$C_d=\mathsf D_d(Y(q^T)+e_1\rho-\operatorname{col}(h_jP)_{j=1}^3)$.
The positive gains above give
$A_d^\top A_d=m_{v,d} I_2$, $m_{v,d}=\|\mathsf D_dB\|_2^2/\lambda^2$.
At $v_d=-A_d^\top C_d/m_{v,d}$ the residual is orthogonal to the
columns of $A_d$. Completing the square gives

$$
 \mathcal V_d=\{v:m_{v,d}|v-v_d|^2\le R_d^2-\|A_d v_d+C_d\|^2\},
 \qquad v\in\mathcal V_E\cap\mathcal V_{12}\cap\mathcal V_3 .
$$

A negative right side gives an empty disk. Pairwise overlap is
insufficient. Require one velocity satisfying all three disks and
the physical and measurement constraints within its label. The
products $kv$ prevent inferring joint convexity from the disk
and interval tests.

All readouts and projections below are conditional on $v$.
When velocity is uncertain take the union over compatible velocities
with their own motion and position restrictions. For moving members
put $a_{12}=h_1^2+h_2^2>0$, $m_{12}=1+k^2a_{12}$.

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
in $k$ for fixed $(v,\phi)$ and a common radius. Use the same line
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
observer errors. At fixed $(v,\phi)$ the readout and hence $r_T,\bar\rho$
and $\bar P$ are affine in $k$. Squared distance to a closed convex
disk is convex. For a common radius the sublevel set on a closed
turn interval is a closed interval or empty. Each tangent inequality
$F_\phi(t)+F_\phi'(t)(k-t)\le R_3^2$ is necessary. A turn-dependent
radius needs a pointwise test or a uniform upper bound. Physical
cuts and unions over angles or velocities need not preserve convexity.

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
by $Z_2^0$. Keep every surviving alternative and its position cut.

**Motion and prediction.** Return to $W_L=P+kJ\rho$ only now.
For $\Delta_T\ge0$ put

$$
 r_\rho^2=a_W\Delta_T/\nu,\quad \sigma_P^2=\Delta_T/a_W,\quad
 M=\alpha I_2+kJ,\quad \bar W_L=\bar P+kJ\bar\rho .
$$

The entire error ellipsoid has the representation

$$
 \rho=\bar\rho+r_\rho u,\qquad W_L=\bar W_L+r_\rho M u+\sigma_P y,\qquad
 |u|^2+|y|^2\le1 .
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
$r_\rho(R(kb_h)+\alpha D_{b_h})u+\sigma_P D_{b_h}y$. Both matrices lie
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

**Same physical forecast.** At $g=1$, $\ell=k=0$ condition on the true $v$ and take exact acceleration and frame rate, ideal center readings, and a radar error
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

### Propagation of the joint history shape

For this comparison, define the physical-lag history from the
same signed backward extension on moving arcs. At rest append
the constant attained pose to the actual incoming history.
Specifically, after a braking stop with elapsed rest time $d_s$,
the distance traveled over the past $\tau$ is
$-A[\tau-d_s]_+^2/2$. An initially stationary history may be
taken constant if the initial error enclosure covers that choice.
For $h_-(t,\tau)=R_E(t)^\top(p_T^{\rm ext}(t-\tau)-p_E(t))$
we have $(\partial_t+rJ)h_-=-\partial_\tau h_- -v$.
Integrating this identity against $\lambda K_j(\lambda\tau)$
and using the kernel recurrence gives
$\nabla_r\mathcal Z_j=\lambda(\mathcal Z_{j-1}-\mathcal Z_j)-v$
with $\mathcal Z_0=\rho$. This holds through braking by continuity.

In complex coordinates $J$ acts as $i$ and $^*$ denotes the
conjugate transpose. Along a compatible velocity history let
$e_z=z^T(v)-\mathcal Z$, $A_z=\lambda L_4$ and
$\mathbf j=(1,2,3,4)^\top$. Subtraction gives

$$
 \dot e_z=(A_z-ir I_4)e_z+d_z,\qquad
 d_z=\lambda e_1 e_\rho+\mathbf j e_a/\lambda-i e_r q^T .
$$

Use a Hermitian bound $P_z\succeq e_z e_z^*$, equivalently
$|c e_z|^2\le cP_z c^*$ for every row $c$. With $q_j^T=\rho_m$
at admission, suppose the extension has backward travel bounded by
$V_{\max}\tau+A_{\max}\tau^2/2$ and $|v|\le v_{\max}$.
Integrating against $k_j$ and including the query offset gives

$$
 |e_{z,j}|\le t_j=\epsilon_\rho+(V_{\max}+v_{\max})j/\lambda+
 A_{\max}j(j+1)/(2\lambda^2),\qquad
 P_z=4\operatorname{diag}(t_1^2,\ldots,t_4^2).
$$

Cauchy–Schwarz proves the bound. For an initial shift $d$ use
$2(P_z+dd^*)$ or enclose the shifted rows directly. Over each
interval take $G_z\succeq d_zd_z^*$, for example

$$
 G_z=3\left(\lambda^2\epsilon_\rho^2 e_1e_1^*
   +\epsilon_a^2\mathbf j\mathbf j^*/\lambda^2+
    \epsilon_r^2 Q\right),\qquad Q\succeq q^T(q^T)^* .
$$

One may use $Q=[\|q^T\|^2]I_4$. This bound allows correlated
errors. Common rotation cancels from the derivative of $e_z e_z^*$.
Young's inequality gives
$d_z e_z^*+e_z d_z^*\preceq\mu e_z e_z^*+G_z/\mu$.
Thus $\dot P_z=A_zP_z+P_zA_z^*+\mu P_z+G_z/\mu$
preserves the bound by variation of constants. With $\mu=\lambda/2$,
$F(s)=\exp(A_z s)$ and constant $G_z$ over a step $h$,

$$
 P_z^+=e^{\mu h}F(h)P_z F(h)^*
       +\mu^{-1}\int_0^h e^{\mu s}F(s)G_z F(s)^*\,ds .
$$

Include interpolation and integration errors in any sampled
enclosure. The shape needs no jump at a braking stop because
both moment stacks are continuous. The conditional state readout
still jumps. Propagate the reached pose and the full post-jump
comparison, preserving the actual braking history. A fictitious
constant past would generally violate the shape bound.


For a moving query let $A_Y$ denote the linear map $Y$ above.
Since $E=A_Y e_z$, the bounds
$\|\mathsf D_d A_Y P_z^{1/2}\|_2$ for $d=12,3$ cover the two
target norms. Enclose over the entire cell before substituting
them into (3b). A stronger auxiliary constraint can only be used
for clearance if the stored entry sets retain that restriction.
The basic update does not require $P_z$.
