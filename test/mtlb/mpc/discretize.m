T=mpc.Ts_;
sysc=ss(A,b,C,D);
sysd=c2d(sysc,T)