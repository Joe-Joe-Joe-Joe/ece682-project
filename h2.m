syms g Ix Iy Iz m s n1 n2 n3

% numerical params from Dong et al
g = 9.81;
Ix = 0.0033;
Iy = 0.0033;
Iz = 0.0058;
m = 0.547;

n1 = 0.1;
n2 = 0.05;
n3 = 0.01;

euler_to_uvw = [0 -g 0;
    g 0 0;
    0 0 0];

A = [zeros(3) zeros(3) eye(3) zeros(3,3);
    zeros(3) zeros(3) zeros(3) eye(3);
    zeros(3) euler_to_uvw zeros(3) zeros(3);
    zeros(3) zeros(3) zeros(3) zeros(3)];
C = [eye(6) zeros(6);
    zeros(3,9) eye(3)];
B = [zeros(8,4);
    -1/m 0 0 0;
    0 1/Ix 0 0;
    0 0 1/Iy 0;
    0 0 0 1/Iz];

% define generalized system

B2 = B;
B1 = [zeros(6,15);
 blkdiag(eye(3)/m, diag([1/Ix, 1/Iy, 1/Iz])) zeros(6,9)];
C1 = [eye(12); 
    zeros(4,12)];
D12 = [zeros(12,4); 
    eye(4)];
C2 = C;
D21 = [zeros(9,6), blkdiag(n1*eye(3), n2*eye(3), n3*eye(3))];
tzero(A,B2, C1, D12)
tzero(A,B1,C2,D21)

%make fun edits
% D12(13,1) = D12(13,1)/10; % thrust
% C1(4:5, 4:5) = C1(4:5, 4:5)*2; % angles
% C1(3,3) = C1(3,3)/4;
% C1(10:12, 10:12) = C1(10:12, 10:12)
% C1(1,1) = C(1,1)*2;
% C1(1:3,1:3) = C1(1:3,1:3)/50; 

% for h2syn
A_ = A;
B_ = [B1 B2];
C_ = [C1; C2];
D_ = [zeros(16,15) D12;
        D21 zeros(9,4)];

P = ss(A_,B_,C_,D_);
pole(P);
[K, CL, gamma] = h2syn(P,9,4);
gamma
observer = struct();
observer.Ac = K.A;
observer.Bc = K.B;
observer.Cc = K.C;
observer.Dc = K.D;
observer.C2 = C2;
observer.tracking_flag=2;
F = 0;

save F.mat observer F