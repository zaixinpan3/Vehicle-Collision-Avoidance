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
The current errors $n$ belong to the declared joint sensor error set $\mathcal N$. Use the physical input that generated each observation. The continuous observation model assumes relative position is available throughout the in-range encounter. At each actual return the compensated input is $\rho_m=y_\rho-\hat\eta_\rho$. Its residual $e_\rho=\rho_m-\rho=(\eta_\rho-\hat\eta_\rho)+n_\rho$ has bound $\|e_\rho\|\le\epsilon_\rho$, for example the sum of the bias-compensation and noise bounds. The joint state retains the same sensor-frame bias across returns.

### Invariant displacement and body velocity

Write $R=R(\psi)$ and let $J$ rotate a planar vector by $\pi/2$. Body acceleration satisfies $a=\dot v+rJv$. For a body-velocity proxy disk $\|v-v_m\|\le d_m$, use
$$
\begin{aligned}
 \dot p_f&=\alpha(p_m-p_f),& g&=p_m-p_f,&
 \nabla_{r_m}b&=-\alpha b+\hat v,\\
 \iota&=\det[b,\hat R^\top g]/(\|b\|^2+\sigma^2),&
 \dot{\hat R}&=\hat R(r_m+k_\psi\iota)J,\\
 \nabla_{r_m}\hat v&=a_m+k_v(v_m-\hat v),&
 \dot{\hat p}&=\hat R\hat v+k_p(p_m-\hat p).
\end{aligned}
$$
Here $\nabla_r x=\dot x+rJx$, $b(0)=0$ and the ideal position filter starts at $p(0)$. All gains are positive. The physical gyro rate $r_m$ drives the target observer. Under a change of world frame $(S,c)$, $g$ and $\hat R$ rotate together while $b,\hat v$ and the innovations are invariant. In particular $\hat w=\hat R\hat v$ rotates with a heading correction. It is a derived quantity.

Let $g_0=p-p_f^0$, where the ideal filter starts at the true position.
Then $\dot g_0=-\alpha g_0+w_E$. With $c(0)=D(0)=0$, propagate
$$
\begin{aligned}
 \dot c&=1-\alpha c, &\dot D&=-\alpha D+c a_E^+,\\
 \zeta&=g_0-cw_E, &\dot\zeta&=-\alpha\zeta-cR_E a .
\end{aligned}
$$
Since $c\ge0$ and $\|a\|\le a_E^+$ throughout the hold, comparison gives
$\|\zeta\|\le D$. Write $e_{f,0}=\|p_f(0)-p(0)\|$ or any upper bound.
For $t$ measured from initialization, the GNSS displacement error satisfies
$$
 E_g=(2-e^{-\alpha t})\epsilon_p+e^{-\alpha t}e_{f,0},
 \qquad \|g-g_0\|\le E_g .
$$
The known initial pose gives $e_{f,0}=0$. Initializing at the first GNSS fix
gives $e_{f,0}\le\epsilon_p$. For $c>0$ intersect $[0,V_E^+]$ with
$$
 \left[(\|g\|-D-E_g)/c,\ (\|g\|+D+E_g)/c\right].
$$
At $c=0$ use the speed prior. At exact straight cruise a certified $a_E^+=0$
gives $D=0$. A larger acceleration allowance widens the interval.

At a sample let $I_V$ be this speed interval and $\mathcal V^-$ the
predicted body-velocity prior. Let $\mathcal P_t$ contain the feasible
yaw rates and vehicle parameters, including $|r-r_m|\le\epsilon_r$.
For the input $u^-$ that generated the IMU reading, set
$$
\begin{aligned}
 \mathcal V_m=\{v\in\mathcal V^-:\;&\|v\|\in I_V,\ \exists(r,\vartheta)\in\mathcal P_t,\\
 &\|a_E^\vartheta(v,r,u^-)-a_m\|\le\epsilon_a\}.
\end{aligned}
$$
Here $a_E^\vartheta=\dot v+rJv$ is the resultant body force divided by
mass in the single-track dynamics. A computable outer box $[L,U]$ is obtained by
covering the prior by boxes in $(v,r,\vartheta)$ and enclosing the
speed norm and both acceleration components on each box. Discard a box only
if its speed interval misses $I_V$ or its acceleration enclosure
misses the IMU error disk. Take coordinate minima and maxima of all
remaining velocity boxes, including unresolved and saturated branches.
The sampled observer uses the available force-consistent lateral interval
and propagated body box for this enclosure. In $[L,U]$ choose
the lateral midpoint. To select a speed inside the certified interval,
put $d_c=\int_0^t e^{-\alpha(t-s)}c(s)\,ds=(c-t e^{-\alpha t})/\alpha$.
For constant inertial acceleration $g_0=cw_E-d_cR_Ea$ exactly.
On a straight arc of fixed direction $d_v$ and constant tangential
acceleration, this gives $V=(\|g_0\|+d_c d_v^\top a)/c$. The sampled
representative clips $(\|g\|+d_c\hat d_v^\top a_m)/c$ to the speed
interval, with $\hat d_v=\hat v/\|\hat v\|$ when the body estimate is
nonzero and zero otherwise. The uncorrected magnitude remains the center of the
analytical speed observation. At startup use the prior representative.
Project the forward component implied by this speed and the lateral
midpoint onto $[L_1,U_1]$. For time-varying acceleration and noisy
directions the disk about the selected proxy still has radius
$e_B=\|\max(|L-v_m|,|U-v_m|)\|$, with a componentwise maximum.
The box midpoint gives the minimum enclosing disk of the box, with radius $\|U-L\|/2$, by its opposite corners. A proxy from the preceding sample covers the next endpoint with
$d_m=\min\{V_E^++\|v_m\|,e_B+h(a_E^++r_E^+V_E^+)\}$ by
$\dot v=a-rJv$. For sampled fixes use the current fix radius plus the
propagated filter radius in place of $E_g$, including the position
interpolation error. Both the speed and heading comparisons then use the
same displacement data.

With exact signals and $\hat v=v$, both $g$ and $Rb$ satisfy $\dot x=-\alpha x+Rv$ with zero initial data. Thus $g=Rb$ and $\dot\theta=-k_\psi q\sin\theta$, $q=\|b\|^2/(\|b\|^2+\sigma^2)$, $\theta=\psi-\hat\psi$. At straight cruise $b=(1-e^{-\alpha t})v/\alpha$ supplies excitation for every nonzero speed. Integrating the half-angle equation gives $\tan(\theta(t)/2)=\tan(\theta(0)/2)\exp(-k_\psi\int_0^t q)$. Rest with position and gyro alone retains the heading ambiguity.

The skew part of the body error contributes zero to its norm derivative. With the stated sensor bounds a cascade of scalar comparisons is
$$
\begin{aligned}
\dot u_v&=-k_vu_v+\epsilon_a+\epsilon_r\|\hat v\|+k_vd_m,\\
\dot B&=-\alpha B+u_v+\epsilon_r\|b\|,\quad D_g=E_g+B,\\
\dot u_\psi&=-k_\psi q\sin u_\psi+\epsilon_r+
 k_\psi\|b\|D_g/(\|b\|^2+\sigma^2),\\
\dot u_p&=-k_pu_p+k_p\epsilon_p+u_v+2\|\hat v\|\sin(u_\psi/2).
\end{aligned}
$$
Initialize each radius to cover its prior and hold the angular comparison at $\pi$ if reached. The displacement bound follows by rotating the body filter, subtracting its ideal counterpart and bounding the GNSS feedthrough and filter error. When $D_g<\|b\|$, the disk geometry gives a heading arc about $\arg g-\arg b$ of half-width $\arcsin(D_g/\|b\|)$. Intersect it with the gyro prior. The body radius has no coordinate-conversion term involving heading.

### Quadratic-phase target motion and its covariant moments

Identify planar vectors with complex numbers. At a moving state write $V>0$, $|d|=1$, $w=Vd$, $a_\parallel=Ad$, $\Omega=\kappa V$ and $\chi=\kappa A$. Since $A,\kappa$ are constant, $\dot\Omega=\chi$. In frozen ego axes the signed backward extension has $s=V\tau-A\tau^2/2$,
$$
 d_-=d\exp(-i\kappa s),\qquad
 h_-=\rho-d\int_0^s e^{-i\kappa x}\,dx.
$$
The signed backward extension for an accelerating moving target may have
negative virtual speed before admission. For the forward moving-to-stop
branch carry $(p_T,d_I,\nu,A,\kappa)$ in inertial axes, with $|d_I|=1$,
$\nu=V>0$ at a moving state, and
$$
 \dot p_T=[\nu]_+d_I,\quad \dot d_I=i\kappa[\nu]_+d_I,\quad
 \dot\nu=A,\quad \dot A=\dot\kappa=0 .
$$
After braking to rest ($A<0$, $\nu\le0$), $d_I$ keeps the incoming course
and $d_s=\nu/A$ is the elapsed time since stopping. In the current
frozen axes put $d=e^{-i\psi_E}d_I$. The backward position $h_-$ above uses
$s_-(\tau)=-A[\tau-d_s]_+^2/2$. This follows by integrating
$[\nu-Au]_+$ from $0$ to $\tau$. The history is constant up to $d_s$
and joins the moving braking history at the stop. A distinct
always-stationary hypothesis holds its pose, has $h_-=\rho$ for all
$\tau$, and retains every compatible body heading. The augmented flow has the semigroup property. The clock advances
additively and integrating speed and course over successive intervals
gives the same pose as integrating over their union. This fixes the moment history at the handoff.
The sampled tracker encloses compatible clocks and retains a stationary
hypothesis whenever its observations permit rest.

For $j=1,\ldots,m$, put $k_j(\tau)=\lambda^j\tau^{j-1}e^{-\lambda\tau}/(j-1)!$ and $T_j=\int_0^\infty k_jh_-d\tau$, $T_0=\rho$. The polynomial travel bound ensures convergence. Each kernel has unit mass. Integration by parts, using $k_j'=\lambda(k_{j-1}-k_j)$ for $j>1$ and the boundary term for $j=1$, gives $DT_jF_0=\lambda(T_{j-1}-T_j)$. Along the extended flow this also holds through the stop. A common translation shifts every moment by the same amount and a common rotation rotates every moment. Thus
$$
 \nabla_r T_j=\lambda(T_{j-1}-T_j)-v,\qquad
 \nabla_{r_m}\hat Z_j=\lambda(\hat Z_{j-1}-\hat Z_j)-\hat v,\quad \hat Z_0=\rho_m .
$$
Only the fixed-dimensional states are propagated. The infinite integral defines the coordinates offline.

### Algebraic reconstruction and rank

Differentiating the chord gives $d e^{-i\kappa s}=d+i\kappa(h_--\rho)$, including the straight limit. Consequently $h_-'=-i(\Omega-\chi\tau)(h_--\rho)-w+\tau a_\parallel$. Multiplying by $k_j$ and using $\tau k_j=(j/\lambda)k_{j+1}$ gives the moving-chart identity
$$
 L_j=\lambda(T_j-T_{j-1})=-w+t_j a_\parallel-i\Omega D_j+i\chi t_jD_{j+1},
 \qquad D_j=T_j-\rho,\quad t_j=j/\lambda .
$$
The real and imaginary parts of $(-1,-i,t_j,it_j,-iD_j,it_jD_{j+1})$ are the rows of $M$ acting on $(\Re w,\Im w,\Re a_\parallel,\Im a_\parallel,\Omega,\chi)$. Four complex moments provide three complex equations and are the smallest count for this unrestricted six-column regression. For four moments the second difference in $j$ eliminates $w$ and $a_\parallel$, leaving one complex equation for the two real unknowns $\Omega,\chi$. Write $\delta^2x=x_3-2x_2+x_1$, $u=-i\delta^2D$, $v=i\delta^2(t_jD_{j+1})$ and $y=\delta^2L$. Then $u\Omega+v\chi=y$. With $[u,v]=\Im(\bar u v)$, the rank condition is $[u,v]\ne0$ and the explicit solution is $\Omega=[y,v]/[u,v]$, $\chi=[u,y]/[u,v]$. The first two rows then recover $w,a_\parallel$. In particular $A=\Re(\bar w a_\parallel)/|w|$, $\kappa=\Omega/|w|$, $f=a_\parallel+i\Omega w$. Four moments alone do not guarantee full rank. For exact constant straight motion write $D_j=-j w_0/\lambda$, with $w_0\ne0$. The second difference forces $\chi=0$. The first two rows then give $w=w_0$ and $a_\parallel=-i\Omega w_0$. Physical collinearity of $a_\parallel$ and $w$ forces $\Omega=0$, so this rank-deficient regression still has a unique physical solution. Under perturbations the rank-independent bounds below apply.

On the declared $A=0$ chart, $L_1=-i\Omega D_1-w$ and subtracting the first two equations gives $(\lambda+i\Omega)(T_2-T_1)=\lambda D_1$. For $V>0$, $D_1$ and the denominator are nonzero. The two complex states give
$$
 \Omega=\lambda\Im\{D_1/(T_2-T_1)\},\qquad w=-(\lambda+i\Omega)D_1.
$$
This includes straight motion. Near rest, retain the physical prior and all compatible orientations. A constant-speed chart cannot certify an unknown accelerating target solely from a small residual.

**Constant-speed turns.**

For $A=0$, $V>0$ and $\Omega\ne0$, set $p=\lambda/(\lambda+i\Omega)$.
The gamma integral gives $D_j=w(p^j-1)/(i\Omega)$. With $\delta_k^2$
starting at row $k$, define $u_k=-i\delta_k^2D$ and
$v_k=i\delta_k^2(t_jD_{j+1})$. Since $\delta_k^2 p^j=p^k(p-1)^2$,
$u_k\ne0$. Differencing $jp^{j+1}$ gives
$$
 \frac{v_k}{u_k}=\frac{(k+2)p-k}{i\Omega},\qquad
 \Im\frac{v_k}{u_k}=\frac{k\Omega^2-2\lambda^2}
 {\Omega(\lambda^2+\Omega^2)} .
$$
Thus the four-moment six-column regression with measured $\rho$ has rank
five precisely at $\Omega=\pm\sqrt{2}\lambda$ on this branch. Five moments
supply $k=1,2$, whose singular rates are disjoint, so the stacked regression
has full column rank at every nonzero constant turn rate. Its smallest singular
value can still approach zero near straight motion.

Even at the two four-moment resonances, a constant-speed turn has a unique
physical preimage given $(\rho,T_1,\ldots,T_4)$, allowing competing states
with unknown acceleration. To see this, write $o_0=\pm\sqrt2$,
$W_0=w_0/\lambda$ for the generating turn and $o=\Omega/\lambda$,
$z=\chi/\lambda^2$, $W=w/\lambda$, $Q=a_\parallel/\lambda^2$ for a
competitor. Here $v_1/u_1=-1/\lambda$, hence $o=o_0+z$. Put
$m_j=p^j-jp^{j+1}+j-1$. Substitution of the observed moments into the
first two rows gives
$$
\begin{aligned}
 W/W_0&=1+(z/o_0)(m_2-2m_1),\\
 Q/W_0&=(z/o_0)(m_2-m_1).
\end{aligned}
$$
If $z\ne0$, the physical identity $oQ=zW$ then requires
$$
 z/o_0=(1+m_1-m_2)/m_1=1/3+io_0/6,
$$
where $p=(1-io_0)/3$ and $m_1=p(1-p)\ne0$. The nonzero imaginary part
excludes a real $z$. Thus $z=0$, $o=o_0$, $W=W_0$ and $Q=0$.

**Theorem (Four-moment physical identifiability).**

Fix $\lambda>0$. On the signed moving chart
$$
\begin{gathered}
 V>0,\qquad |b|\le B,\quad |o|\le B,\\
 b=\frac{A}{\lambda V},\qquad o=\frac{\kappa V}{\lambda},\qquad B=\frac1{30},
\end{gathered}
$$
the four complex moments $(T_1,\ldots,T_4)$ uniquely determine
$(\rho,V,d,A,\kappa)$. The inverse requires one real polynomial of degree at
most three and complex arithmetic. The current radar fix is optional.


**Proof.**

Put $W=w/\lambda$, $\ell_j=T_j-T_{j-1}$, $X_j=T_j-T_1$ and
$H=W+ioD_1$. Physical collinearity and $\chi/\lambda^2=bo$
give the moment identities
$$
 \ell_j=(jb-1)H+io(jbX_{j+1}-X_j).
$$
Eliminating $H$ between rows $j,j+1$ yields $N_j(b)=ioK_j(b)$ with
$$
\begin{aligned}
 N_j(x)&=(1-(j+1)x)\ell_j-(1-jx)\ell_{j+1},\\
 K_j(x)&=(1-(j+1)x)\ell_{j+1}\\
       &\quad -(j+1)x(1-jx)\ell_{j+2}.
\end{aligned}
$$
This identity holds for every $j\ge2$ with the required moments. At $b=0$
it gives $\ell_j=(1+io)\ell_{j+1}$. Use $N=N_2$, $K=K_2$ for the four-state
complex chain. Explicitly,
$$
\begin{aligned}
 N(x)&=(1-3x)\ell_2-(1-2x)\ell_3,\\
 K(x)&=(1-3x)\ell_3-3x(1-2x)\ell_4 .
\end{aligned}
$$
A physical $b$ is a root of the real cubic
$\widetilde F(x)=\Re\{N(x)\overline{K(x)}\}$. When $K(b)=0$, retain the
original condition $N(b)=0$.

For the quantitative proof on this chart put
$r_-=\ell_2/\ell_3-1$, $r_+=\ell_4/\ell_3-1$. The estimate below bounds
$|\ell_3|$ away from zero. Writing $n=N/\ell_3$ and $k=K/\ell_3$ gives

$$
\begin{aligned}
 n(x)&=-x+(1-3x)r_-,\\
 k(x)&=1-6x+6x^2-3x(1-2x)r_+,\\
 F(x)&=\Re\{n(x)\overline{k(x)}\}.
\end{aligned}
$$
We prove $|k(x)|>0.78$ and $|F(x)|\ge |x-b|/3$ on $[-B,B]$.

Let $E_j$ denote expectation for a unit-rate gamma variable $z$ of shape $j$.
An integration by parts in the chord integral yields
$S_j=-\ell_j/W=E_j f(z)$ with
$f(z)=(1-bz)\exp[-io(z-bz^2/2)]$. Another gives
$S_j-S_{j-1}=E_j f'(z)$ for $j\ge2$. Using
$|e^{it}-1|\le |t|$, $E_j z=j$ and $E_j z^2=j(j+1)$ gives
$$
\begin{aligned}
 |S_3-1|&\le 3B+B(3+6B)<0.21,\\
 |S_j-S_{j-1}|&\le B+B[1+2jB+j(j+1)B^2]\\
 &<0.077\qquad (j=3,4).
\end{aligned}
$$
In particular $|\ell_3|>0.79|W|$ and $|r_\pm|<0.1$.
Write $k_0=1-6x+6x^2\ge0.8$. Then $|k-k_0|<0.011$.
For the divided difference $k[x,b]$ (the derivative at $x=b$),
$|k[x,b]|\le6+12B+3(1+4B)/10<6.75$. Hence
$h=n'-io k[x,b]$ satisfies $|h+1|<0.3+6.75B=0.525$.
Subtracting $n(b)=io k(b)$ gives
$$
\begin{aligned}
 F(x)&=(x-b)\Re\{h\overline{k(x)}\},\\
 -\Re\{h\overline{k(x)}\}&\ge(1-0.525)k_0-(1+0.525)0.011>1/3 .
\end{aligned}
$$
Thus $|\widetilde F(x)|=|\ell_3|^2|F(x)|\ge |\ell_3|^2|x-b|/3$, and $b$ is the unique root in the declared interval, including at either
endpoint. Recover $o=\Im(N(b)/K(b))$. For a fixed real pair $(b,o)$ put
$a_j=jb-1$ and $Y_j=\ell_j-io(jbX_{j+1}-X_j)$. Rows 2 and 3 give
$Y_j=a_jH$. Their common solution and the first row give
$$
\begin{aligned}
 H&=(a_2Y_2+a_3Y_3)/(a_2^2+a_3^2),\\
 D_1&=(b-1)H+iobX_2,\quad \rho=T_1-D_1,\\
 W&=H-ioD_1,\quad V=\lambda|W|,\quad d=W/|W|,\\
 A&=\lambda bV,\qquad \kappa=\lambda o/V .
\end{aligned}
$$
The denominator is $13(b-5/13)^2+1/13$ for every real $b$.
These equations define a complex linear map
$(\rho,W)^\top=L(b,o)T$ at fixed parameters. Its rows have sums
$1$ and $0$, respectively, because each $Y_j$ uses only differences.
On compatible straight-cruise moments $W=T_1-T_2$ and
$\rho=2T_1-T_2$. On arbitrary measured moments the two-row formula
at $b=o=0$ gives $W=(T_1-T_3)/2$.
Every physical preimage in the chart must satisfy these same equations.
$\square$

On compact subsets of this chart with $V\ge V_->0$, the inverse is
Lipschitz in fixed physical units (with chord distance for $d$). Indeed,
for two exact data sets $X,Y$, the secant bound gives
$|b_X-b_Y|\le3|F_X(b_Y)-F_Y(b_Y)|$. The increment ratios have denominators
bounded below by $0.79V_-/\lambda$. The remaining divisions in the inverse
also have positive uniform margins there. The forward moments are Lipschitz
by the chord integral and the finite gamma moments of its parameter
derivative bounds.

**Corollary (Five moments at a prescribed bandwidth).**

Fix $\lambda>0$ and any finite $O\ge0$. There exists $\epsilon(O)>0$ such
that five moments alone give a unique algebraic physical inverse on
$V>0$, $|o|\le O$, $|b|\le\epsilon(O)$.

**Proof.**

Eliminate rows $j,j+1$ for $j=2,3$. For each pair put
$r_-^{j}=\ell_j/\ell_{j+1}-1$, $r_+^{j}=\ell_{j+2}/\ell_{j+1}-1$,
$c=j+1$. Its cubic is $F_j=\Re(n_j\overline{k_j})$, where
$$
\begin{aligned}
 n_j(x)&=-x+(1-cx)r_-^{j},\\
 k_j(x)&=1-2cx+jcx^2-cx(1-jx)r_+^{j}.
\end{aligned}
$$
Both cubics vanish at the physical $x=b$. On $b=0$, the exact increments
are $-Wp^j$ with $p=(1+io)^{-1}$, including $p=1$ at straight cruise.
Here $r_-^{j}=io$, $r_+^{j}=p-1$. Holding these data fixed gives
$$
 F_j'(0)=-1+c\Re(io p)=(j o^2-1)/(1+o^2).
$$
The larger absolute slope for $j=2,3$ is at least $1/7$ (its minimum
occurs at $o^2=2/5$). On the compact strip $b=x=0$, $|o|\le O$, the
normalized increment denominators $p^{j+1}$ are bounded away from zero
and $k_j(0)=1$. Continuity of the gamma integrals and of the polynomial
coefficients therefore gives one $\epsilon(O)<1/4$ keeping the
denominators nonzero and each $F_j'(x)$ within $1/14$ of its corresponding
constant-speed value $F_j'(0)$ at $b=0$, for all
$|b|,|x|\le\epsilon(O)$. At each $o$ the pair with larger initial slope
is strictly monotone on the entire candidate interval. Thus the two
cubics have precisely one common real root there. The two-row formula recovers the remaining state.
$\square$

At $\lambda=6$ s$^{-1}$ the bounds $10\le V\le20$ m/s, $|A|\le2$ m/s$^2$,
$|\beta_C|\le0.015$ rad and $l_C=1.6$ m give $|b|\le1/30$ and
$|o|\le20\sin(0.015)/(6\cdot1.6)<1/32$. The four-moment theorem covers this entire
moving domain, including braking and straight motion. The dimensionless
restrictions give the sufficient relative bandwidth condition $\lambda\ge30\max\{|A|/V,|\kappa|V\}$. Identifiability on arbitrary moving domains
with larger rates remains open. The stated sideslip limit corresponds to
a minimum turn radius of $106.7$ m. At $V=10$ m/s on a $20$ m radius,
the turn term alone requires $\lambda\ge15$ s$^{-1}$ for this theorem.
A second chart describes the limit at a braking stop. Use the signed
clock $\nu$, including its negative values after absorption, and set
$$
 \ell=|\nu|/\lambda+|A|/\lambda^2,\quad
 (\alpha,a)=\big(\nu/(\lambda\ell),A/(\lambda^2\ell)\big).
$$
For $\ell>0$ put $U=\ell d$ and $\omega=\kappa\ell$. Then
$|\alpha|+|a|=1$. On the moving overlap $b=a/\alpha$,
$o=\omega\alpha$, and $W=\alpha U$. For braking, the backward and
forward dimensionless arc lengths are
$$
 s_-(z)=\int_0^z[\alpha-av]_+\,dv,\qquad
 S_h=\int_0^{\lambda h}[\alpha+av]_+\,dv .
$$
For other moving states retain the signed backward extension
$s_-(z)=\alpha z-az^2/2$. Substituting physical arc length $\ell x$
in the history and flow integrals gives
$$
 \begin{aligned}
 T_j&=\rho-U\,\mathbb E_j\!\int_0^{s_-(z)}e^{-i\omega x}\,dx,\\
 p_T(h)&=\rho+U\int_0^{S_h}e^{i\omega x}\,dx .
 \end{aligned}
$$
Thus the same two-column section applies at the stopping instant
$(\alpha,a)=(0,-1)$. At elapsed stop age $d_s=\nu/A$, put
$c=\lambda d_s$. The physical backward arc has length
$|A|[z-c]_+^2/(2\lambda^2)$, giving
$|T_j-\rho|\le |A|\mathbb E_j[(z-c)_+^2]/(2\lambda^2)$.
Dominated convergence makes this bound vanish as $c\to\infty$.
The incoming course remains part of the branch at rest. Assigning a
zero clock at every stationary observation would repeatedly predict
the history of a newly stopped vehicle. An always-stationary target has
$T_j=\rho$ and its own heading prior. Although the normalized clock lies
on a compact diamond, $\ell$ and $|\omega|$ can grow for an unbounded
stop age. The executable retains its reciprocal parameter cells and
stopped branch; this chart establishes equivalence at the transition.

Every positive bandwidth defines the observer and the moving-state
containment test. As a braking target approaches rest, $b$ can be
unbounded. Its physical prior must cover these moving states. The construction uses the signed virtual
history on a moving arc. The absorbing stop retains its separate physical
consistency set.

### Recursive joint error certificate

Let $e=\hat Z-T$, $A_J=\lambda(N-I)$ with ones on the first subdiagonal of $N$, $b_J=\lambda e_1$, $\delta v=\hat v-v$, $\delta r=r_m-r$. Then
$$
 \dot e=(A_J-irI)e+b_J e_\rho-\mathbf1\delta v-i\delta r\hat Z .
$$
Nominal propagation is the product of a common unit complex phase and $e^{-\lambda h}\sum_{j=0}^{m-1}(\lambda hN)^j/j!$. In the maximum of the four channel Euclidean norms the induced factor is
$M_4(h)=e^{-\lambda h}\sum_{j=0}^3(\lambda h)^j/j!$.
The last row attains this bound for equal initial channel errors.
At $\lambda=6$ s$^{-1}$ and $h=0.5$ s, $M_4=0.6472$, and
the single-pole factor is $0.0498$. In fixed axes with constant radar and velocity errors, $e_j^{\rm ss}=e_\rho-j\delta v/\lambda$, so its second channel difference vanishes. With rotating axes the common skew transport remains in the error equation. The controller conditions on one persistent sensor bias per physical hypothesis. For positive Young rates with sum $\mu<2\lambda$, use the Hermitian shape $P=P^*\succeq0$ and $e\in P^{1/2}\mathbb B_{\mathbb C^m}$. Propagate
$$
\begin{aligned}
 \dot P={}&A_JP+PA_J^*+\mu P+\epsilon_\rho^2 b_Jb_J^*/\mu_\rho\\
 &+u_v^2\mathbf1\mathbf1^*/\mu_v+\epsilon_r^2\hat Z\hat Z^*/\mu_r .
\end{aligned}
$$
For $P\succ0$ put $y=P^{-1}e$. On $e^*y=1$, each common input
$v_k d_k$ contributes at most $\mu_k+|d_k|^2|y^*v_k|^2/\mu_k$
to the energy derivative. These terms are covered by $y^*\dot P y$,
and $2\Re(-ir e^*y)=0$. Positive-definite initial limits give the
closed ellipsoid for singular shapes. For the same nominal history,
initial shape and rates, the real-channel comparison injects
$2\Re(\hat Z\hat Z^*)$ in the yaw term. Subtracting the new yaw shape
leaves $\bar{\hat Z}\hat Z^\top\succeq0$. Variation of constants
propagates that difference by congruence, hence $P_{\rm Herm}\preceq
P_{\rm real}$. Equality is possible. In the sampled frame update the
rotation error is one complex multiplier on the vector of moment arms,
with modulus bounded by the yaw chord. Its outer shape is the squared
chord times the Hermitian outer product of these arms.
At admission initialize all estimates at the radar fix. The travel part of row $j$ has radius $r_j=V_+j/\lambda+A_+j(j+1)/(2\lambda^2)$ by the first two gamma moments. A valid initial shape is $2(\epsilon_\rho^2\mathbf1\mathbf1^\top+m\operatorname{diag}(r_j^2))$.

For a held radar input $\rho_m(t_k)$ in body coordinates, with age at most $h_s$, the
kinematics $\dot\rho=w-v-rJ\rho$ give the intersample residual bound
$$
 \epsilon_\rho^{\rm hold}
 =\epsilon_\rho+h_s(V_C^++V_E^++r_E^+\rho^+),
$$
where all four maxima cover the entire hold. Use this bound in the
radar forcing of the comparison for such an input. The sampled tracker
instead interpolates endpoint fixes transported to common frozen axes.
Given valid endpoint enclosures, the chord defect in those axes is at
most $a_C^+h_s^2/8$ under an inertial acceleration bound. A missed
return requires a propagated endpoint enclosure.

To transfer an enclosure to floating point, suppose validated step
bounds, accumulated from admission, give
$\|\hat Z-\widetilde Z\|_2\le d_Z$ and
$P\preceq\widetilde P+d_P I$ for a Hermitian computed shape.
For any $\xi>0$ a sufficient shape about $\widetilde Z$ is
$$
 (1+\xi)(\widetilde P+d_P I)+(1+\xi^{-1})d_Z^2 I .
$$
This follows by adding the two support bounds in each unit direction
and squaring. Such validation must cover the actual sampled inputs,
frame transport, integration and roundoff, with outward enclosures
through decoding and prediction. The current tolerance padding alone establishes no
floating-point inclusion guarantee.

Write $T=(T_1,\ldots,T_4)^\top$ in complex coordinates. The real rows
$$
\begin{aligned}
 q_N(x)^\top&=(3x-1,\ 2-5x,\ 2x-1,\ 0),\\
 q_K(x)^\top&=(0,\ 3x-1,\ 1-6x^2,\ -3x(1-2x))
\end{aligned}
$$
give $N=q_N^\top T$ and $K=q_K^\top T$. For the complex row $c^\top=q^\top-io p^\top$, the image of the error
ellipsoid is the disk of squared radius $c^\top P\bar c$, since the row
$c^\top P^{1/2}$ maps the complex unit ball onto the disk of radius
$\|c^\top P^{1/2}\|_2$, including at zero support.
Expansion gives $q^\top Pq+o^2p^\top Pp-2o\Im(q^\top Pp)$.

Put $\hat N=q_N^\top\hat Z$, $\hat K=q_K^\top\hat Z$. For each candidate
$(x,o)$ the ellipsoid intersects the complex hyperplane $N(x)=ioK(x)$
exactly when
$$
\begin{aligned}
 Q(x,o)&=\mathsf A(x)o^2+\mathsf B(x)o+\mathsf C(x)\le0,\\
 \mathsf A&=|\hat K|^2-q_K^\top Pq_K,\\
 \mathsf B&=-2\Im(\hat N\overline{\hat K}-q_N^\top Pq_K),\\
 \mathsf C&=|\hat N|^2-q_N^\top Pq_N .
\end{aligned}
$$
Thus $\mathcal D_t=\mathcal D_{\rm prior}\cap\{Q\le0\}$ contains the true
moving parameters at every bandwidth. A hyperplane can also contain moment
vectors outside the physical image. For $P=0$ the test recovers the exact
complex equation, even if every increment vanishes. Uniqueness uses the
separate hypotheses of the four-moment theorem.

For a rectangular prior $|o|\le O$, a candidate $x$ survives if either
endpoint has $Q\le0$, or all three conditions
$\mathsf A>0$, $|\mathsf B|\le2\mathsf A O$ and
$4\mathsf A\mathsf C-\mathsf B^2\le0$ hold. This follows by minimizing
the quadratic on the closed interval and includes the constant, linear
and tangent cases. As a test in $x$ these are univariate polynomial
inequalities. A concave quadratic can retain both tails in $o$.
Enclosing complete intervals of $x$ and retaining unresolved cells gives
a finite-budget outer projection. Its soundness in real arithmetic is
independent of the choice of a representative root.

For a candidate $(b,o)$ write $c=q_N(b)-io q_K(b)$,
$r=c^\top\hat Z$, $s=c^\top P\bar c$. Then $Q=|r|^2-s$. Write the moment
ellipsoid as $\hat Z+P^{1/2}\mathbb B_{\mathbb C^4}$. When $s>0$ and
$Q\le0$, its section by $c^\top T=0$ has center, shape factor and
remaining squared radius
$$
\begin{aligned}
 T_c&=\hat Z-P\bar c\,r/s,\qquad \eta=1-|r|^2/s,\\
 P_c&=P-P\bar c\,c^\top P/s .
\end{aligned}
$$
Indeed the minimum-norm solution of $c^\top P^{1/2}u=-r$ is
$u_*=-P^{1/2}\bar c\,r/s$. All solutions add a Hermitian-orthogonal
null-space vector with squared norm at most $\eta$ inside the unit ball.
Thus the section is $T_c+\sqrt{\eta}\,P_c^{1/2}\mathbb B_{\mathbb C^4}$,
including singular $P$. At tangency this section is a point. If $s=0$,
the section is empty for $r\ne0$ and equals the original ellipsoid for
$r=0$.

Its joint image in $(\rho,W)$ has center $LT_c$ and Hermitian shape
$\eta LP_cL^*$. For either complex decoder row $q^\top$ the exact marginal
is a disk centered at $q^\top T_c$, with squared radius
$$
 e_q^2=\eta\left(q^\top P\bar q-
                |q^\top P\bar c|^2/s\right).
$$
Each disk lies inside its unconditioned projection. For $s>0$ and
$q^\top P\bar q>0$, the two radii are equal precisely when
$r=0$ and $q^\top P\bar c=0$. The joint image
retains the position--velocity cross term. Exactness holds for this
ellipsoid section at fixed parameters. The physical moment image may
be smaller. A common translation of all moments cancels from $W$.
A body-fixed radar bias during a turn need not induce such a translation.

For uncertain parameters take the union over all surviving pairs.
One finite-budget enclosure uses a central normal $c_0$ and output row
$q_0^\top$ on each bounded cell. Bound the row variations on the whole
cell by $|(c-c_0)^\top T|\le d_c$ and $|(q-q_0)^\top T|\le d_q$.
The row sums are constant. Hence componentwise coefficient variations
may be multiplied by bounds on $|T_i-T_1|$ and summed.
Put $s_0=c_0^\top P\bar c_0$, $r_0=c_0^\top\hat Z$ and, for $s_0>0$,
$g=q_0^\top P\bar c_0/s_0$. The same orthogonal decomposition gives a
disk centered at $q_0^\top\hat Z-g r_0$ of radius
$$
\begin{aligned}
 &d_q+|g|d_c+\sqrt{\eta_0 (q_0-gc_0)^\top P\overline{(q_0-gc_0)}},\\
 &\eta_0=1-[|r_0|-d_c]_+^2/s_0 .
\end{aligned}
$$
Every compatible point satisfies $|c_0^\top T|\le d_c$ and consumes at
least $[|r_0|-d_c]_+^2/s_0$ of the squared unit radius. This proves the
cell bound when $\eta_0\ge0$. With unresolved numerical support use the
unconditioned disk and $d_q$. Unbounded cells retain their physical and
radar bounds. A second conditioning step uses the complete signed moving history.
For $z\sim\mathrm{Gamma}(j,1)$ set $s_z=z-bz^2/2$ and
$$
 a_j=-\mathbb E_j\!\int_0^{s_z} e^{-iox}dx,\qquad
 H=[\mathbf1,a],\quad T=H\theta,\quad \theta=(\rho,W)^\top.
$$
This follows by scaling the backward arc by $|W|$. The cubic and
quadratic tests keep their algebraic form. For a surviving pair with
$P\succ0$ and $H$ of column rank two, set $M=H^*P^{-1}H$ and
$\theta_0=M^{-1}H^*P^{-1}\hat Z$. Orthogonality of the whitened
residual gives the exact fixed-pair section
$$
\begin{aligned}
 r^2&=\|P^{-1/2}(\hat Z-H\theta_0)\|^2,\\
 (\theta-\theta_0)^*M(\theta-\theta_0)&\le1-r^2 .
\end{aligned}
$$
A negative right side excludes the pair. The physical speed, sideslip
and other priors still apply. Since $c^\top H=0$, every physical
section passes the first test. For a whole parameter cell, let
$|a-a_0|\le d_a$ componentwise, including quadrature error.
With $CC^*=P$, replace the whitened unit radius by
$1+W_+\|\,|C^{-1}|d_a\|_2$ for $|W|\le W_+$. Whitened QR then
gives an outer section using $H_0=[\mathbf1,a_0]$. The cell variation
of the chord is at most
$z^2\delta_b/2+s_{z,0}^2\delta_o/2$ before Gamma averaging.
For numerical integration, linear interpolation on each bin of width
$k$ costs at most $k^2\sup(|b|+|o|(1-bz)^2)/8$ times its Gamma mass;
the remaining tail is bounded by the integral of $z+|b|z^2/2$.
For a singular or unresolved solve keep the algebraic enclosure.
The implementation uses the unconditioned bound when a numerical support is poorly resolved. A more precise current radar fix may
also supply a nominal representative through the first two moment rows.
Propagate each velocity disk with its associated parameter cell through
$V=\lambda|W|$, $A=\lambda bV$ and, for strictly positive lower speed,
$\kappa=\lambda o/V$. Use the curvature prior when the speed interval
reaches zero. Apply these moving constraints only to moving hypotheses.
An already absorbed target retains its position, latent parameters and
every compatible body heading.

## 3. From ISS to a joint prediction

Let $z$ denote a joint physical state and $\Phi_h^u(z)$ its flow under a common admissible input. It carries the same persistent parameters through the encounter. At time $s$, let $C_s$ contain the states consistent with the current output and observer bounds. With $H$ the bias-inclusive sensor map above, the joint restriction on the extended state is
$$
 C_s=\left\{z:\ (g_{E,z},\nu_{E,z})\in E_s,\quad y(s)-H(z,u^-)\in\mathcal N,\quad
 \hat Z(s)-T(\xi_z)\in P(s)^{1/2}\mathbb B_{\mathbb C^m}\right\}. \tag{3}
$$
Here $u^-$ denotes the applied input that generated the observation. The target component of $z$ retains its branch and the signed clock and incoming course where applicable. In a sampled update, impose raw measurements at their observation times, and use propagated bounds or a validated intersample enclosure between returns. Every moving member of this set satisfies the quadratic moment constraint. Its interval projections enclose the physical parameters used for clearance. Successive forecasts inherit nesting from the propagated joint prior.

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

**Corollary (direct prediction from conditioned moments).** Fix the axes and origin at the current ego pose. At a moving state
and fixed $(b,o)$ put $\tau=\lambda h$ and define
$$
\begin{aligned}
 S&=S_b(\tau)=\int_0^\tau[1+bu]_+\,du,\\
 D_h&=\int_0^S e^{iox}\,dx
     =S\operatorname{sinc}(oS/2)e^{ioS/2},\\
 q_h&=q_\rho+D_h q_W .
\end{aligned}
$$
If $1+b\tau<0$, the integral for $S$ ends at $-1/b$, so the
prediction stays at the stopping pose. For every $h\ge0$, the target center is
$p_T^{E_t}(h)=\rho+D_hW=q_h^\top T$. On a nonempty conditional moment
section its image is exactly the complex disk with center $q_h^\top T_c$
and squared radius
$$
\begin{aligned}
 r_h^2&=\eta q_h^\top P_c\bar q_h\\
 &=\Sigma_{\rho\rho}+2\Re(\overline{D_h}\Sigma_{\rho W})
       +|D_h|^2\Sigma_{WW},
\end{aligned}
$$
where $\Sigma=\eta LP_cL^*$. Physical priors may restrict this disk
further. For a redundant constraint use the original center and shape
with $\eta=1$.

**Proof.** The substitutions $V=\lambda|W|$, $A=\lambda bV$ give
$s(h)=|W|S$ and $\kappa s(h)=oS$. Integrating the rotating course
over this arc gives $D_hW$, also at $o=0$ and after a future stop.
Applying the row $(1,D_h)$ to the joint image gives the disk.
Positive semidefiniteness implies
$r_h\le\sqrt{\Sigma_{\rho\rho}}+|D_h|\sqrt{\Sigma_{WW}}$
for these same parameters and this same section.

For a bounded cell centered at $(b_0,o_0)$ with half-widths
$\delta_b,\delta_o$, put $S_0=S_{b_0}(\tau)$ and $D_0=D_h(b_0,o_0)$.
The positive part is 1-Lipschitz. Splitting the chord at $S_0$ and
using $|e^{iox}-e^{io_0x}|\le x\delta_o$ gives
$$
 |D_h-D_0|\le d_D=\tfrac12\tau^2\delta_b+\tfrac12S_0^2\delta_o .
$$
If $\Delta q_\rho,\Delta q_W$ bound the componentwise decoder-row
variations, the prediction-row variation is bounded componentwise by
$$
 \Delta q_h=\Delta q_\rho+|D_0|\Delta q_W+
               d_D(|q_{W,0}|+\Delta q_W).
$$
Since $q_h^\top\mathbf1=1$, multiplying these entries by bounds on
$|T_i-T_1|$ and summing supplies $d_q$ for the whole-cell disk above.
Retain physical travel bounds on unbounded or unresolved cells.
For a moving candidate with $|W|>0$ and $|l_T o|<|W|$, the body heading in the fixed axes is
$$
 \arg W+oS-\arcsin(l_T o/|W|)\pmod{2\pi}.
$$
Enclose $oS$ by interval multiplication, using that $S_b(\tau)$ is
nondecreasing in $b$. Combine the course arc of the velocity disk,
this turn interval and the physical sideslip interval, then bound
circular distance to the common nominal heading. A disk reaching zero
can use the full course circle and the sideslip prior.
An already absorbed branch contributes its current position enclosure
and compatible fixed headings for every horizon.

For cell or branch disks with centers $m_B(h)$ and radii $r_B(h)$,
a bound about one nominal target center $\hat p_T(h)$ is
$R_C(h)=\sup_B(|m_B(h)-\hat p_T(h)|+r_B(h))$.
This includes initial position uncertainty. Additional physical or
radar-derived bounds may be intersected at the same horizon. The
sampled controller queries the two conditional images with the row
$(1,D_h)$ before each control solve. For the full model the fixed-pair
disk has center $(1,D_h)\theta_0$ and squared radius
$(1-r^2)(1,D_h)M^{-1}(1,D_h)^*$. Over a cell, using $D_0$ adds
$d_D W_+$ to its radius. The controller bounds each disk about the
common nominal center, takes the tighter valid radius on each cell,
then the supremum over cells and compatible stopped states. It
intersects the resulting footprint bounds with the separate physical
forecast in the same axes. On an unbounded tail with $|b|\ge b_0>0$, the travel prior can
use $V\le |A|_{\max}/(\lambda b_0)$. An entirely unresolved chart
retains the full travel prior.

At a fixed moving parameter pair, a directional footprint query can
also retain the dependence of heading on velocity. Write the joint
section center as $(\rho_0,W_0)$ and its shape as $\Sigma$. For
$v=\Sigma_{WW}>0$, $k=\Sigma_{\rho W}/v$, the slice at $W$ is the
disk with center $m=\rho_0+k(W-W_0)$ and squared radius
$$
 e^2=(\Sigma_{\rho\rho}-v|k|^2)(1-|W-W_0|^2/v).
$$
This follows by projecting onto the velocity row of the complex unit
ball and its orthogonal complement. For a unit direction $n$ and body
vertices $c_j$, the exact lower support of this section with its
velocity-only priors is
$$
 \inf_{W\in\mathcal W}\left\{
 \Re[\bar n(m+D_hW)]-e+
 \min_j\Re[\bar n e^{i\psi_h(W)}c_j]\right\}.
$$
Here $\mathcal W$ intersects the velocity disk with the moving prior,
including $W\ne0$ and admissible sideslip, and $\psi_h$ is the body
heading given above. Extra position constraints can only raise the
infimum. For $v=0$, positive semidefiniteness fixes $W=W_0$ and
leaves the position radius $\sqrt{\Sigma_{\rho\rho}}$. A prediction
from a moving state keeps its terminal heading after a future stop.
An already absorbed hypothesis uses its retained heading.
The controller applies a bounded refinement during the existing witness
recheck. Write $W=W_0+\sqrt v\,u$ with $|u|\le1$. On a square
of half-width $d$ centered at $u_i$, let $m_i$ be its distance to zero.
For the central chord $D_0$, the conditional center is affine in $u$
with slope $s=\Sigma_{\rho W}/\sqrt v+D_0\sqrt v$. Its projection on
$n$ varies about the square midpoint by at most
$d(|\Re(\bar n s)|+|\Im(\bar n s)|)$. The remaining position radius
is at most $\sqrt{(\Sigma_{\rho\rho}-v|k|^2)(1-m_i^2)}$ on a tile
intersecting the unit disk. Add the whole-parameter-cell chord error
$d_D W_+$. On the same tile, enclose the argument and modulus of $W$,
bound sideslip through $l_T o/|W|$, and enclose the accumulated turn
using both extremes of $b$ and $o$. Infima and suprema of the vertex
projections on the resulting heading interval bound the footprint there.
A tile reaching zero uses the entire course circle and the sideslip prior.

Sixteen squares cover the disk. Taking extrema over tiles, parameter
cells, and compatible absorbed poses gives a pair of supports on each
axis of the existing footprint box. Intersecting these bounds preserves
the original enclosure whenever a tail, physical section, or velocity
variance is unresolved. The finite tiling supplies a real-arithmetic
outer bound on the support query and uses no local minimizer.

The marginal clearance calculation starts from a relative-position disk
of radius $r_\rho$ and enclosures for $(V,A,\kappa,\gamma)$ obtained from
the physical parameter consistency set above. For each scalar interval
take the largest deviation of its endpoints from the nominal value.
Denote these radii by $b_V,b_A,b_\kappa$ and let $k_+$ bound the absolute
true curvature within the physical sideslip domain. For a disk of radius $e_W<|W_c|$ centered at $W_c$, the
course half-width about $\arg W_c$ is $\arcsin(e_W/|W_c|)$. Add the
wrapped angle to the nominal course to obtain $b_\gamma$, capped at $\pi$.
Use the full circle for an unresolved disk. Map the curvature interval
through $\beta=\arcsin(l_T\kappa)$ and bound its deviation from the nominal
sideslip by $b_\beta$. Keep the stopped orientation prior whenever the
absorbing branch remains compatible.

Let $\hat s$ be the nominal arc length at $h$. The positive part is 1-Lipschitz, so $|s-\hat s|\le b_s=hb_V+h^2 b_A/2$, including different future stopping times. At arc coordinate $x$ the course angles differ by at most $b_\gamma+x b_\kappa$. Integrating the direction difference up to $\hat s$ and bounding the unmatched length by $b_s$ gives a displacement allowance $b_p$. The body heading allowance follows from $\psi_T=\gamma+\kappa s-\beta$ with $\gamma$ the initial course,
$$
\begin{aligned}
 b_p&=b_s+\hat s b_\gamma+\tfrac12\hat s^2 b_\kappa,\\
 b_\psi&=b_\gamma+k_+b_s+\hat s b_\kappa+b_\beta .
\end{aligned}
$$
Put $w(b)=2\sin(\min\{\pi,b\}/2)$. With both center bounds about the same nominal and a uniform heading bound, the total target vertex allowance is $a^T_j=\min\{R_C,r_\rho+b_p\}+\|c_j\|w(b_\psi)$. Use the available center bound if only one is computed. All vertex allowances refer to the same nominal motion and hold uniformly over $\Theta_t$. In particular, a target already at its absorbing stop has zero displacement and retains its initial heading. If both moving and stopped states are compatible and the moving chart is inapplicable on the whole set, any common upper bound $s^+(h)$ on distance traveled gives $b_p(h)=s^+(h)+\hat s(h)$ by the triangle inequality, and $b_\psi(h)=\pi$ bounds the heading error. The initial relative-position allowance is taken uniformly from the sensor or observer bounds.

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

**One polygon on a continuous time interval.** Fix a common input and $I_j=[a,b]$ of length $h_j$. At each endpoint $m\in\{a,b\}$ form the nominal footprint difference $Z_m=\widehat B_T(m)\oplus(-\widehat B_E(m))$ in the initial ego axes. Let $a_m$ bound the norm error of every relative vertex difference at $m$ for every $z\in\Theta_t$. With the total target vertex allowance, the triangle inequality gives $a_m=\max_i a_i^E(m)+\max_\ell a_\ell^T(m)$. Assume that throughout $\Theta_t$ the relative vertex velocities are absolutely continuous on $I_j$ with $\|\ddot D_{i\ell}\|\le M_j$ almost everywhere. Summing the two rigid-body bounds $\|\ddot p\|+\|c\|(|\dot r|+r^2)$ for corner $c$ suffices. An interval with a velocity jump requires separate bounds on its smooth pieces or a bound covering the jump.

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

Each endpoint difference polygon has at most eight vertices, so the
hull has at most sixteen. Put $s(P)=\operatorname{sd}_P(0)$, positive
outside. The common-normal distance dual gives
$$
 s(P)=\max_{\|n\|=1}\min_{x\in P} n^\top x,\qquad
 g(\Phi_h^u(z))\ge s(P_j)-\varepsilon_j .\tag{6a}
$$
for every compatible trajectory throughout the interval. Outside, the
normal from the origin to the closest point realizes the maximum, even
when that point is a vertex. Inside, the nearest supporting face gives
the negative boundary distance. Thus projecting the origin onto each
closed edge segment and testing containment evaluates the same signed dual.

For a fixed unit normal $n$, let $L_a,L_b$ lower-bound its endpoint
projections including footprint error. The interpolation remainder gives
$$
 L(h;n)=(1-\theta)L_a+\theta L_b
             -\tfrac12 M_j(h-a)(b-h),\quad \theta=(h-a)/h_j .
$$
Then $g(h)\ge L(h;n)$. With the exact hull witness and the original
endpoint allowances, $L(h;n)\ge s(P_j)-\varepsilon_j$. Other valid
certificates may supply a smaller constant deficit cap $C_j$. Let
$\mathcal N_j$ contain the swept-hull witness and available endpoint
rectangle separation directions. Normalize each direction and evaluate both endpoint supports separately
for every direction. All are valid at every time on the hold, so use
$\xi_j(h)=\min\{C_j,[d_*-\max_{n\in\mathcal N_j}L(h;n)]_+\}$.
Including the hull witness can only reduce its deficit. The common
quadratic remainder cancels from each pairwise difference. Split at
the affine crossings within each label, then take the pointwise maximum
of the clipped label deficits. Parallel or coincident witnesses need no
switch. This refinement uses the distance-dual witnesses already
available from the rectangles and hull. A straight accelerating
trajectory still needs its temporal interpolation remainder. For each
persistent label retain the coefficients and cap in the original hold
clock. The common density is their pointwise maximum. Split at real
crossings between quadratics, zero and caps. On each piece the integral
of the active polynomial $p$ is its width times its midpoint value
plus $p''$ times the cube of the width divided by 24. Restriction to
a suffix clips this same clock. Zero-duration endpoints contribute
zero area. If compatible motions pass on opposite sides, their common convex enclosure can contain the origin even when each motion is safe. For a rectangle centered at the reference point, all four corner radii coincide. Under the above vertex bounds the maximum at a given endpoint then costs no extra margin across corners; taking the larger of the two endpoint allowances can still cost margin.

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

### Transferring clearance from an admitted trajectory

Fix an actual handoff time, one compatible physical state and parameter, and one realization of the subsequent hold clock. Compare the retained input and a proposed input from that same state. The target pose agrees on both flows. If the ego reference points differ by at most $e_p(s)$ and the headings differ by at most $e_\psi(s)$, corresponding ego vertices differ by at most
$$
 e_B(s)=e_p(s)+a_E\,2\sin\!\big(\min\{\pi,e_\psi(s)\}/2\big).
$$
Here $a_E$ includes the offset of the rectangle from the reference point. The extrema of a unit projection over the ego rectangle change by at most $e_B$. Taking the minimum over relative vertices and the maximum over the unit circle in (5) gives $g^{\rm new}\ge g^{\rm old}-e_B$, also in overlap. Uniform bounds over common physical states transfer to the information set. With the signed reserve $m=\underline g^{\rm old}-d_*$, the new deficit density is bounded by $[e_B-m]_+$. Storing only the clipped deficit loses positive reserve. On a common control prefix, the entire previous density may be copied. Bounds on several methods can be intersected pointwise for the same physical histories and clock. A large upper bound leaves the acceptance test unresolved. Input limits, state-domain residence, terminal membership and every applicable budget still require witnesses. The target cancels only in common inertial coordinates for the same target history.

**A local paired Fiala bound.** Write the signed lateral force as $-\operatorname{sgn}(x)D[1-(1-q)^3]$, with tangent slip $x$, stiffness $C>0$, $D\ge0$ and $q=\min(C|x|/(3D),1)$ for $D>0$. Inside adhesion, the magnitudes of the slip and capacity derivatives are $C(1-q)^2$ and $3q^2-2q^3$. In saturation they are bounded by zero and one, respectively. Continuity across the seams and $|F_y|\le D$ at $D\downarrow0$ give
$$
 |\Delta F_y|\le C|\Delta x|+|\Delta D|.
$$
The physical axle loads are fixed on a paired history. Their capacities can be differenced as bounded square roots of $1-\beta^2$ at the two actual commands, including full braking. Equivalently $\beta=\sin\chi$ gives $D=F_{\max}\cos\chi$. Endpoint force values do not require differentiating the square root with respect to $\beta$.

For a steered hold on the pure dynamic branch, choose an outer velocity box $v\le v_x\le V,\ |v_y|\le y,\ |r|\le r_+$, with $v>4$ m/s for the default blend. Both entrance sets must fit in its interior after inflating by uniform componentwise absolute derivative bounds times the duration. This first-exit test proves residence for both trajectories. For $|\delta|\le d<1$, put $w_+=y+l_f r_+$ and $l=v(1-d^2/2)-w_+d>0$. The front tangent has magnitude at most $t=(w_++Vd)/l$ throughout the box. Differentiating $\tan(\arctan((v_y+l_f r)/v_x)-\delta)$ along a segment in the box gives
$$
 |\Delta x_f|\le(1+t^2)\left[
 w_+|\Delta v_x|/v^2+
 (|\Delta v_y|+l_f|\Delta r|)/v+|\Delta\delta|\right].
$$
The rear tangent is $(v_y-l_r r)/v_x$. Substitution in the two resolved axle forces, the Coriolis terms and the road load yields a scalar comparison $D^+e\le Ae+B$ for the weighted maximum velocity error. Here $B$ bounds the forcing for this particular command pair. For a substep of length $s$, $e^+\le e+s\varphi_1(As)(Ae+B)$. If $0\le z=As\le 1/2$, the positive exponential series gives
$$
 \varphi_1(z)\le 1+z/2+z^2/6+z^3/24+z^4/[120(1-z/6)] .
$$
Integrate the resulting speed and yaw-rate suprema to bound position and heading on the whole substep. An unproved residence test gives no transfer certificate. This construction certifies a local difference given its physical entrance set. It does not construct the initial full-state information tube.

**Straight motion through the low-speed blend and reset.** For zero steering, $v_y=r=0$ is invariant. With symmetric axle friction $\mu\le\mu_+$, nonpositive input $\beta$, and $K=\mu g$, the scalar field is $\dot v=K\beta s(v)-R(v)/m$. Here $s=w+(1-w)\tanh(v/v_b)$, where $w$ is the nondecreasing dynamic blend weight. Both $s$ and the default passive road load are nondecreasing for $v\ge0$. Rest is invariant. For two trajectories under the same friction, $D^+|\Delta v|\le g\mu_+|\Delta\beta|$. With $k=g\mu_+|\Delta\beta|$, a hold of duration at most $S$ gives
$$
 e_p^+\le e_p+Se_v+\tfrac12 kS^2,\qquad e_v^{\rm pre}\le e_v+Sk .
$$
At a nonpositive-drive hold end the executable resets speeds below $v_b/5$ to zero. Identical states under identical commands reset together. If either branch might reset differently, add $v_b/5$ to the speed bound before the next hold. Both corrections lie in $[0,v_b/5]$. Forward speed is also bounded by the entry upper speed everywhere. Position has no reset. The transfer pairs identical realized switching times. It does not compare a jittered vehicle with a nominal fixed-clock reference.

Let the $j$-th dispatch be in $[t_a+jh,t_a+jh+\tau]$, $0\le\tau<h$, with the first command applied at $t_a$. Every hold lasts in $[h-\tau,h+\tau]$. A constant nonnegative hold density $\bar\xi_j$ may be charged at $(h+\tau)\bar\xi_j$. Its backward sums bound all executable suffixes. A replacement at $j$ must cover its actual root and fit the ancestor's suffix allowance. An executable certificate retains the epoch, object identity, commands, tubes, signed margins, suffix allowances and terminal law. Given persistent actuator and model contracts, the next command and allowance are indexed with a constant number of scalar operations and indexed reads, independent of the number of stored holds. A new enclosing box with a different center does not invalidate the old physical flow. A contradictory observation or unaccounted applied prefix invalidates the execution premise.

For the straight example a neutral command is a realizable terminal law. A nondecelerating lead already at least as fast as the ego upper speed maintains the terminal gap. For any forward lead with an absorbing stop, let $V$ bound ego handoff speed. The default rolling term gives $\dot v\le-gc_{\rm rr}\,v/(v_{\rm tr}+V)$ by $\tanh x\ge x/(1+x)$ for $x\ge0$. Thus reserving $V(v_{\rm tr}+V)/(gc_{\rm rr})$ beyond the design clearance at handoff covers all remaining ego travel. Downward speed resets preserve both terminal constructions. These are sufficient tests on this longitudinal submodel. General road encounters retain the terminal construction above.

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
 \xi(h;U)=\max_k\xi_{j,k}(h;U)\quad(h\in I_j),\qquad
 B(U)=\sum_j\int_{I_j}\xi(h;U)\,dh.
$$
Here $k$ ranges over compatible labels and $\xi(h)=0$ for $h\ge H$. Then $\mathcal V(\Theta_t,T)\le D_t(U)\le B(U)$. For a newly constructed certificate the control criterion is $\operatorname{lex\,min}_U(B(U),J_{\rm CLF}(U))$ under robust admissibility, terminal membership and the available common budget cap. A representable feasible nominal control with $B=J_{\rm CLF}=0$ attains both minima. The polygon approximation can reject a plan feasible for (8).
The sampled solver stores the polynomial coefficients and the constant cap
for every hold and label. The normalized hold integrals enter the
common and persistent-label budget tests. Peak deficits remain available
for contact checks and the zero-deficit search. In a positive-budget
IPOPT solve the callback evaluates the integrated objective; terminal
membership is enforced separately. Numerical acceptance uses the
replayed trajectory and the available suffix budget.

Restriction applies to $\xi$ just as it does to $u$. The original bound remains valid at every surviving physical time, even when a cut falls inside an interval. The plan family must admit the resulting shortened first interval and the certified terminal tail, with the actual actuator state at the cut. If the new intervals or outer enclosures differ, (9) alone says nothing about a freshly computed polygon budget. The inherited density on the original intervals supplies the feasible continuation. New certificates may replace it when their common budget satisfies
$$
 B_{t+\delta}\le\int_\delta^\infty \xi_t(h)\,dh
 =B_t-\int_0^\delta \xi_t(h)\,dh . \tag{10}
$$
The pair consisting of a control and its density is the object selected at a control boundary. Under the shift and containment hypotheses the old pair, restricted at the actual duration of the executed prefix, is already admissible. A candidate family $U(\alpha)=U^-+\mathcal B\alpha$ with $U(0)=U^-$ may restrict a search without restricting this stored pair. A replacement requires the actuator and state constraints, terminal membership, the cap in (10), and a lexicographic improvement over the available incumbent. Otherwise executing the incumbent gives the same budget induction. This argument needs neither convergence of the candidate generator nor a global minimizer. If computation overlaps actuation, the root set, applied prefix and density restriction must all refer to the actual handoff time.

At first admission a feasible certificate is required. On an executed prefix its density dominates the physical deficit. For locally finite plan changes covering the encounter, let $C(t)=\int_a^t[d_*-g(z(s))]_+\,ds$ and let $B_{\rm rem}(t)$ be the remaining integral of the active density. Between changes $\frac{d}{dt}(C+B_{\rm rem})\le0$ almost everywhere. At a change (10) gives the same inequality across the jump. Thus
$$
 C(t)+B_{\rm rem}(t)\le B_a. \tag{11}
$$
In particular, $B_a=0$ preserves $d_*$. If $g(z(a))\ge d_*$ and the realized clearance is $L_g$-Lipschitz with $L_g>0$, a current shortfall $q$ costs at least $q^2/(2L_g)$ by integrating the backward triangle with slope $L_g$. Hence $g(z(t))\ge d_*-\sqrt{2L_gB_a}$, strictly positive when $2L_gB_a<d_*^2$. One valid $L_g$ is the sum of both center-speed bounds and both products of maximum corner radius and yaw-rate bound. For $L_g=0$ the initial clearance persists. A positive budget by itself permits contact. The guarantee covers the active encounter under the stated physical contract. Confirmed departure ends it and any later detection requires fresh admission.

A label-specific extension uses a cover of physical histories. At
admission give each label $k$ an allowance $B_{a,k}$ covering its
certified future integral. Every surviving history must descend from a
compatible parent under the applied flow and measurement restriction.
Debit each parent's executed integral before copying its remaining
allowance to each child. For parent $p$ and child $k$, the rule is
$$
 \int_0^\infty\xi_{t+\delta,k}(h)\,dh\le B_{t+\delta,k}
 \le B_{t,p}-\int_0^\delta\xi_{t,p}(h)\,dh .
$$
Empty histories may be removed.
If labels merge, retain the parent-specific accounts and conditional
densities for their histories, or certify the merged density against
every inherited remainder. Keeping just the largest parent remainder
could spend budget already used on another history. Along the ancestry
of the true history the debits telescope, giving
$C(t)+B_{{\rm rem},k_*}(t)\le B_{a,k_*(a)}$, where $k_*(a)$ denotes
its admission ancestor. The inherited suffix is a candidate whenever
the represented histories, controls and densities admit restriction.
An optional merge can lose that candidate and must then be omitted.
For fixed labels $\max_k\int\xi_k\le\int\max_k\xi_k$.
The executable retains its common cap and additional tests on surviving
labels. The ancestry extension would permit a separate budget design.
