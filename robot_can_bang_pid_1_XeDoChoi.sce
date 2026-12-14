// =====================================================================
//  ROBOT TỰ CÂN BẰNG - NHÓM XE ĐỒ CHƠI (0,808 kg | GA25-370 280 RPM)
//  TỪ THÔNG SỐ CƠ KHÍ THẬT -> MÔ HÌNH -> TÌM PID -> MÔ PHỎNG
//
//  Cách chạy: mở file trong SciNotes, bấm Execute (F5).
//  Quy ước:  gốc tọa độ tại TRỤC BÁNH XE, x hướng đi tới (Y_CAD - 50mm), z hướng lên
//            theta > 0 : thân nghiêng về phía +x
//            F     > 0 : lực đẩy xe về phía +x
//            e = 0 - theta  ->  các hệ số PID mang dấu ÂM
// =====================================================================
funcprot(0); clc;
if ~isdef("export_png") then export_png = %t; end   // %t: tự động lưu 4 đồ thị ra PNG
if ~isdef("animate")    then animate    = %t; end   // %f: bỏ hoạt hình
if ~isdef("out_dir")    then out_dir    = pwd(); end

// ---------------------------------------------------------------------
//  Hàm tiện ích: quán tính riêng quanh trục ngang (trục bánh) qua tâm
// ---------------------------------------------------------------------
function I = I_tam(m, dx, dz)          // tấm/hộp: dx dọc hướng đi, dz chiều dày
    I = m*(dx^2 + dz^2)/12;
endfunction
function I = I_cot(m, R, h)            // trụ đứng bán kính R, cao h
    I = m*(3*R^2 + h^2)/12;
endfunction

// =====================================================================
//  BƯỚC 1. KHAI BÁO LINH KIỆN THÂN ROBOT NHÓM XE ĐỒ CHƠI (m_tổng = 0,808 kg)
//  Nguồn tọa độ: CAD khung 3 tầng (160x100x3 mm, trụ 40 mm) + giải phối cảnh ảnh
//  Sàn 1 nằm trên trục bánh: z1 = +0,018 m; Sàn 2: z2 = +0,061 m; Sàn 3: z3 = +0,104 m
//  Mỗi dòng: [khối lượng (kg), x tâm (m), z tâm (m), quán tính riêng (kg.m^2)]
// =====================================================================
z1 = 0.018;
z2 = z1 + 0.043;   // + 3mm mica + 40mm trụ
z3 = z2 + 0.043;   // + 3mm mica + 40mm trụ

ten = [
  "San 1 (Mica 3mm)"; "San 2 (Mica 3mm)"; "San 3 (Mica 3mm)";
  "Tru duoi 1"; "Tru duoi 2"; "Tru duoi 3"; "Tru duoi 4";
  "Tru tren 1"; "Tru tren 2"; "Tru tren 3"; "Tru tren 4";
  "2 Dong co GA25 + ga L"; "Mach cau H L298N Do";
  "Cum Pin 3S + Hop + BMS + Buck"; "Board STM32F407VET6";
  "ESP32-C6 + MPU-6050"; "Cong tac KCD1 + Jack DC099";
  "Bo day noi + oc vit + tru nho"
];

than = [ ..
  0.054,  0.000, z1,          I_tam(0.054, 0.100, 0.003);   // tấm 160x100x3 mm
  0.054,  0.000, z2,          I_tam(0.054, 0.100, 0.003);
  0.054,  0.000, z3,          I_tam(0.054, 0.100, 0.003);
  0.006,  0.044, z1 + 0.0215, I_cot(0.006, 0.003, 0.040);   // 4 trụ đồng 40 mm tầng 1-2
  0.006,  0.044, z1 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.006, -0.044, z1 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.006, -0.044, z1 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.006,  0.044, z2 + 0.0215, I_cot(0.006, 0.003, 0.040);   // 4 trụ đồng 40 mm tầng 2-3
  0.006,  0.044, z2 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.006, -0.044, z2 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.006, -0.044, z2 + 0.0215, I_cot(0.006, 0.003, 0.040);
  0.190,  0.000, 0.000,       0.190*(0.0125^2)/2;           // 2 động cơ Ø25mm gắn đồng trục bánh
  0.028, -0.022, z1 + 0.0225, I_tam(0.028, 0.043, 0.026);   // L298N (Y_CAD=28mm => x=-22mm)
  0.176,  0.000, z2 + 0.0125, I_tam(0.176, 0.060, 0.022);   // 3x Lishen 18650 + hộp + BMS + Buck
  0.048, -0.002, z3 + 0.0155, I_tam(0.048, 0.07245, 0.010); // STM32F407VET6 (Y_CAD=48mm => x=-2mm)
  0.018,  0.000, z3 + 0.0080, I_tam(0.018, 0.025, 0.010);   // ESP32-C6 + MPU-6050 ở tâm trục bánh
  0.022, -0.033, z3 + 0.0020, I_tam(0.022, 0.020, 0.020);   // KCD1 + DC-099 mép sau
  0.040, -0.015, z2 + 0.0100, I_tam(0.040, 0.030, 0.060)    // Bó dây nối + trụ nhỏ
];

// Phần xe (2 bánh cao su Ø65 mm + khớp nối lục giác, tổng cộng toàn xe = 0,808 kg)
r      = 0.0325;   // bán kính bánh (m)
m_banh = 0.038;    // khối lượng 1 bánh + khớp đồng (kg)
m_truc = 0.000;    // cụm motor đã tính trong mảng 'than' vì lắc theo thân robot
H_ve   = 0.130;    // chiều cao thân dùng để vẽ hoạt hình (m)

// Môi trường
g    = 9.81;       // m/s^2
bx   = 0.01;       // ma sát lăn (N.s/m)
d_th = 0.001;      // cản khớp xoay (N.m.s/rad)

// =====================================================================
//  BƯỚC 1b. ĐỘNG CƠ GA25-370 12V 280RPM (Hshop.vn, hộp số 21.3:1)
// =====================================================================
tau_dc = 0.196;    // mô-men cực đại MỖI động cơ (2.0 kg.cm = 0.196 N.m)
so_dc  = 2;
tau_m  = 0.02;     // thời hằng đáp ứng lực của động cơ (s)
Fmax   = so_dc*tau_dc/r;

// ---------------------------------------------------------------------
//  Tính thông số tổng hợp
// ---------------------------------------------------------------------
mi = than(:,1);
m  = sum(mi);
l  = sum(mi.*than(:,3))/m;                 // chiều cao trọng tâm
xc = sum(mi.*than(:,2))/m;                 // lệch trọng tâm theo x
I_truc = sum(than(:,4) + mi.*(than(:,2).^2 + than(:,3).^2));
I  = I_truc - m*(l^2 + xc^2);              // quán tính quanh trọng tâm
Iw = 0.5*m_banh*r^2;                       // 1 bánh (đĩa đặc)
M  = 2*m_banh + m_truc;
Meq = M + 2*Iw/r^2;                        // khối lượng tương đương của xe

P = struct("m",m, "l",l, "I",I, "Meq",Meq, "g",g, "bx",bx, "dth",d_th, ..
           "Fmax",Fmax, "tau",tau_m);

mprintf("\n=====================================================\n");
mprintf(" BƯỚC 1. THÔNG SỐ TÍNH TỪ LINH KIỆN (NHÓM XE ĐỒ CHƠI)\n");
mprintf("=====================================================\n");
mprintf(" %-30s %8s %8s %8s\n", "Linh kiện", "m (kg)", "x (m)", "z (m)");
for k = 1:size(than,1)
    mprintf(" %-30s %8.4f %8.3f %8.4f\n", ten(k), than(k,1), than(k,2), than(k,3));
end
mprintf(" ------------------------------------------------------------\n");
mprintf(" Khối lượng thân      m   = %.4f kg\n", m);
mprintf(" Khối lượng 2 bánh    M   = %.4f kg  (Tổng toàn xe = %.4f kg)\n", M, m + M);
mprintf(" Khối lượng tương đương Meq = %.4f kg\n", Meq);
mprintf(" Chiều cao trọng tâm  l   = %.5f m\n", l);
mprintf(" Quán tính quanh trục     = %.6f kg.m^2\n", I_truc);
mprintf(" Quán tính quanh t.tâm I  = %.6f kg.m^2\n", I);
mprintf(" Lực động cơ tối đa  Fmax = %.2f N\n", Fmax);
if abs(xc) > 1e-6 then
    mprintf(" !! Trọng tâm lệch %.2f mm theo x: góc cân bằng tĩnh ~ %.2f độ\n", ..
            xc*1000, -atan(xc/l)*180/%pi);
end

// =====================================================================
//  BƯỚC 2. MÔ HÌNH TUYẾN TÍNH HÓA
// =====================================================================
function [A, B, al, be] = mo_hinh(P)
    Mm = [P.Meq+P.m, P.m*P.l; P.m*P.l, P.I+P.m*P.l^2];
    Mi = inv(Mm);
    A = zeros(4,4); B = zeros(4,1);
    A(1,2) = 1; A(3,4) = 1;
    A([2 4],[1 3]) = Mi*[0 0; 0 P.m*P.g*P.l];
    A([2 4],[2 4]) = Mi*[-P.bx 0; 0 -P.dth];
    B([2 4]) = Mi*[1; 0];
    al = A(4,3);  be = -B(4);
endfunction

[A, B, al, be] = mo_hinh(P);
p_ho = spec(A);
mprintf("\n=====================================================\n");
mprintf(" BƯỚC 2. MÔ HÌNH  theta'''' ≈ %.2f*theta - %.2f*F\n", al, be);
mprintf("=====================================================\n");
mprintf(" Cực hệ hở: %s\n", strcat(msprintf("%.2f\n", real(p_ho)), "  "));
mprintf(" Cực dương %.2f -> không điều khiển, robot ngã với thời hằng %.1f ms\n", ..
        max(real(p_ho)), 1000/max(real(p_ho)));
mprintf(" Điều kiện tối thiểu để đứng được: |Kp| > %.2f N/rad\n", al/be);

// =====================================================================
//  BƯỚC 3. TÌM PID BẰNG ĐẶT CỰC + QUÉT + MÔ PHỎNG PHI TUYẾN
//  Cực mong muốn: (s^2 + 2*zeta*wn*s + wn^2)(s + p),  p = pr*wn
// =====================================================================
function K = pid_dat_cuc(wn, zeta, pr, al, be)
    p  = pr*wn;
    Kp = -(wn^2 + 2*zeta*wn*p + al)/be;
    Kd = -(2*zeta*wn + p)/be;
    Ki = -(wn^2*p)/be;
    K  = [Kp, Ki, Kd];
endfunction

function yd = f_robot(y, Fc, Fd, P)
    xd = y(2); th = y(3); thd = y(4); Fa = y(5);
    c = cos(th); s = sin(th);
    a11 = P.Meq + P.m;  a12 = P.m*P.l*c;  a22 = P.I + P.m*P.l^2;
    r1 = Fa + Fd - P.bx*xd + P.m*P.l*thd^2*s;
    r2 = P.m*P.g*P.l*s - P.dth*thd + Fd*P.l*c;
    dt_ = a11*a22 - a12^2;
    yd = [xd; (a22*r1 - a12*r2)/dt_; thd; (a11*r2 - a12*r1)/dt_; (Fc - Fa)/P.tau];
endfunction

function [T, Y, F] = mo_phong(P, K, S)
    N = round(S.tend/S.Ts);  h = S.Ts/S.nsub;
    y = [0; 0; S.th0; 0; 0];  z = 0;  u_ra = 0;
    T = zeros(1, N+1);  Y = zeros(5, N+1);  F = zeros(1, N+1);
    Y(:,1) = y;  n = N + 1;
    for k = 1:N
        t = (k-1)*S.Ts;
        th_m = y(3) + S.n_th(k);  thd_m = y(4) + S.n_g(k);
        e = -th_m;
        u = K(1)*e + K(2)*(z + e*S.Ts) - K(3)*thd_m;
        if abs(u) < P.Fmax then z = z + e*S.Ts; end
        u = max(min(u, P.Fmax), -P.Fmax);
        uc = u_ra;  u_ra = u;
        for j = 1:S.nsub
            tj = t + (j-1)*h;
            Fd = 0; if tj >= S.tp & tj < S.tp + S.wp then Fd = S.Fp; end
            k1 = f_robot(y, uc, Fd, P);
            k2 = f_robot(y + h/2*k1, uc, Fd, P);
            k3 = f_robot(y + h/2*k2, uc, Fd, P);
            k4 = f_robot(y + h*k3, uc, Fd, P);
            y = y + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
        T(k+1) = k*S.Ts;  Y(:,k+1) = y;  F(k+1) = uc;
        if abs(y(3)) > %pi/2 then n = k + 1; break; end
    end
    T = T(1:n);  Y = Y(:,1:n);  F = F(1:n);
endfunction

function [J, Fpk, thpk, ts, nga, rung] = danh_gia(T, Y, F, S)
    th = Y(3, :);
    iw = find(T >= S.tp - 0.5 & T < S.tp);
    if iw == [] then rung = %inf; else rung = stdev(F(iw)); end
    J = inttrap(T, T.*abs(th));
    Fpk = max(abs(F));  thpk = max(abs(th));
    idx = find(T < S.tp & abs(th) > 0.5*%pi/180);
    if idx == [] then ts = 0; else ts = T(max(idx)); end
    nga = thpk > %pi/4 | T($) < S.tend - 1e-6;
endfunction

// Thiết lập bộ điều khiển và cảm biến thật (TIM6 = 200 Hz => Ts = 0.005 s)
Ts     = 0.005;
sig_th = 0.1*%pi/180;
sig_g  = 0.5*%pi/180;

S = struct("th0", 5*%pi/180, "tp", 1.5, "wp", 0.01, "Fp", 10, "tend", 3, ..
           "Ts", Ts, "nsub", 5);
rand("seed", 1);
Nn = round(S.tend/S.Ts);
S.n_th = sig_th*rand(1, Nn, "normal");
S.n_g  = sig_g*rand(1, Nn, "normal");
pr      = 0.2;
wn_list = 4:2:40;
z_list  = [0.5 0.6 0.7 0.8 1.0];
F_du_tru = 0.8;
rung_max = 0.05*Fmax;

ca_ten = ["Danh nghĩa"; "Thân nặng +20%"; "Trọng tâm cao +20%"; ..
          "Trọng tâm thấp -20%"; "Động cơ chậm x2"];
ca_hs  = [1 1 1; 1.2 1 1; 1 1.2 1; 1 0.8 1; 1 1 2];

function Pk = sai_lech(P, h)
    Pk = P;  Pk.m = P.m*h(1);  Pk.l = P.l*h(2);
    Pk.I = P.I*h(1)*h(2)^2;    Pk.tau = P.tau*h(3);
endfunction

mprintf("\n=====================================================\n");
mprintf(" BƯỚC 3. QUÉT %d BỘ PID x %d TRƯỜNG HỢP SAI LỆCH\n", ..
        size(wn_list,"*")*size(z_list,"*"), size(ca_hs,1));
mprintf("=====================================================\n");
R = [];
for z = z_list
    for wn = wn_list
        K = pid_dat_cuc(wn, z, pr, al, be);
        dat = %t;
        for c = 1:size(ca_hs,1)
            [T, Y, F] = mo_phong(sai_lech(P, ca_hs(c,:)), K, S);
            [Jc, Fc, thc, tsc, ngac, rc] = danh_gia(T, Y, F, S);
            if c == 1 then J = Jc; Fpk = Fc; thpk = thc; ts = tsc; rung = rc; end
            if ngac | Fc > F_du_tru*Fmax | rc > rung_max then dat = %f; break; end
        end
        R = [R; wn, z, K, J, Fpk, thpk, ts, bool2s(dat), rung];
    end
end
ok = find(R(:,10) == 1);
if ok == [] then
    error("Không bộ PID nào đạt. Hãy tăng lực động cơ hoặc giảm tau_m.");
end
[tmp_, ord] = gsort(-R(ok,6));  ord = ok(ord);
mprintf("\n Đạt yêu cầu: %d / %d bộ. Các bộ tốt nhất:\n", size(ok,"*"), size(R,1));
mprintf("\n %4s %5s %8s %8s %7s %8s %7s %7s %7s\n", "wn", "zeta", "Kp", "Ki", "Kd", "ITAE", "F max", "t_xl", "rung");
for k = ord(1:min(5, size(ord,"*")))'
    mprintf(" %4.0f %5.1f %8.2f %8.2f %7.3f %8.5f %6.2fN %6.2fs %6.3fN\n", R(k,[1:7 9 11]));
end
best = ord(1);
wn_b = R(best,1);  z_b = R(best,2);  K = R(best,3:5);
Kp = K(1); Ki = K(2); Kd = K(3);

// =====================================================================
//  BƯỚC 4. KIỂM CHỨNG: cực vòng kín + từng trường hợp sai lệch
// =====================================================================
Acl = [A, zeros(4,1), B;
       0 0 -1 0 0 0;
       [0 0 -Kp -Kd Ki -1]/tau_m];
p_kin = spec(Acl);
mprintf("\n=====================================================\n");
mprintf(" BƯỚC 4. KIỂM CHỨNG BỘ PID ĐƯỢC CHỌN\n");
mprintf("=====================================================\n");
mprintf(" Cực vòng kín liên tục (phần thực): %s\n", strcat(msprintf("%.2f\n", real(p_kin)), "  "));
KQ_ben = list();
for c = 1:size(ca_hs,1)
    [Tk, Yk, Fk] = mo_phong(sai_lech(P, ca_hs(c,:)), K, S);
    [Jk, Fpk_k, thk, tsk, ngak, rk] = danh_gia(Tk, Yk, Fk, S);
    KQ_ben($+1) = list(Tk, Yk);
    kq = "đứng vững"; if ngak then kq = "NGÃ"; end
    mprintf(" %-22s góc max %5.2f độ, lực max %5.2f N, rung %5.3f N -> %s\n", ca_ten(c), ..
            thk*180/%pi, Fpk_k, rk, kq);
end

mprintf("\n=====================================================\n");
mprintf(" KẾT QUẢ: BỘ PID CHUẨN (wn = %g rad/s, zeta = %g)\n", wn_b, z_b);
mprintf("=====================================================\n");
mprintf(" Kp = %.2f;  Ki = %.2f;  Kd = %.3f;\n", Kp, Ki, Kd);

// =====================================================================
//  BƯỚC 5. ĐỒ THỊ + HOẠT HÌNH
// =====================================================================
if getscilabmode() <> "NWNI" then
    function luu(f, ten_file)
        if export_png then xs2png(f, out_dir + "/" + ten_file); end
    endfunction

    f1 = scf(1); clf(f1); f1.figure_size = [900 520];
    mau = ["blue", "green", "magenta", "orange", "black"];
    hh = []; nh = [];
    for i = 1:size(z_list,"*")
        k = find(R(:,2) == z_list(i));
        plot(R(k,1), R(k,6));
        e = gce(); e = e.children(1); e.foreground = color(mau(i));
        e.thickness = 2; e.mark_style = 9; e.mark_foreground = color(mau(i));
        hh = [hh; e]; nh = [nh; "zeta = " + string(z_list(i))];
    end
    kx = find(R(:,10) == 0);
    if kx <> [] then
        plot(R(kx,1), R(kx,6), "rx"); e = gce(); e = e.children(1);
        e.mark_size = 8; hh = [hh; e]; nh = [nh; "Không đạt"];
    end
    plot(wn_b, R(best,6), "rp"); e = gce(); e = e.children(1); e.mark_size = 16;
    hh = [hh; e]; nh = [nh; "Được chọn"];
    a1 = gca(); a1.log_flags = "nln";
    legend(hh, nh, 2);
    xgrid(); xlabel("wn (rad/s)"); ylabel("ITAE (nhỏ = tốt, thang log)");
    title(msprintf("Quét PID xe 0,808 kg (280 RPM) - chọn wn = %g, zeta = %g", wn_b, z_b));
    luu(f1, "hinh1_quet_pid.png");

    [T, Y, F] = mo_phong(P, K, S);
    f2 = scf(2); clf(f2); f2.figure_size = [900 750];
    subplot(3,1,1); plot(T, Y(3,:)*180/%pi, "b"); xgrid();
    ylabel("Góc nghiêng theta (độ)"); title(msprintf("Đáp ứng mô phỏng: Kp = %.2f, Ki = %.2f, Kd = %.3f", Kp, Ki, Kd));
    subplot(3,1,2); plot(T, Y(1,:), "r"); xgrid(); ylabel("Vị trí x (m)");
    subplot(3,1,3); plot(T, F, "k"); plot([0 S.tend], [Fmax Fmax], "r--");
    plot([0 S.tend], -[Fmax Fmax], "r--"); xgrid(); ylabel("Lực đẩy F (N)"); xlabel("Thời gian t (s)");
    luu(f2, "hinh2_dap_ung.png");

    f3 = scf(3); clf(f3); f3.figure_size = [900 520];
    so_wn = [6, wn_b, min(wn_b + 10, max(wn_list))];
    so_mau = ["green", "blue", "red"];  hh = [];
    for i = 1:3
        Ki_ = pid_dat_cuc(so_wn(i), z_b, pr, al, be);
        [Ti, Yi, Fi] = mo_phong(P, Ki_, S);
        plot(Ti, Yi(3,:)*180/%pi);
        e = gce(); e = e.children(1); e.foreground = color(so_mau(i)); e.thickness = 2;
        hh = [hh; e];
    end
    legend(hh, ["Chậm  wn = 6"; "Chọn  wn = " + string(wn_b); "Gắt  wn = " + string(so_wn(3))], 1);
    xgrid(); xlabel("Thời gian t (s)"); ylabel("Góc nghiêng theta (độ)");
    title("So sánh 3 mức wn (cùng zeta = " + string(z_b) + ")");
    luu(f3, "hinh3_so_sanh.png");

    f4 = scf(4); clf(f4); f4.figure_size = [900 520];
    m4 = ["blue", "red", "magenta", "green", "black"];  hh = [];
    for k = 1:length(KQ_ben)
        plot(KQ_ben(k)(1), KQ_ben(k)(2)(3,:)*180/%pi);
        e = gce(); e = e.children(1); e.foreground = color(m4(k)); e.thickness = 2;
        hh = [hh; e];
    end
    legend(hh, ca_ten, 1); xgrid(); xlabel("Thời gian t (s)"); ylabel("Góc nghiêng theta (độ)");
    title("Kiểm chứng bền vững: cùng bộ PID khi thông số robot sai lệch");
    luu(f4, "hinh4_ben_vung.png");

    if animate then
        x = Y(1,:); th = Y(3,:);
        f5 = scf(5); clf(f5);
        a = gca(); a.isoview = "on";
        plot([min(x)-1, max(x)+1], [-r, -r], "k");
        xpoly([x(1), x(1)+H_ve*sin(th(1))], [0, H_ve*cos(th(1))]);
        than_ve = gce(); than_ve.thickness = 5; than_ve.foreground = color("blue");
        xarc(x(1)-r, r, 2*r, 2*r, 0, 360*64);
        banh = gce(); banh.thickness = 2;
        for k = 1:10:size(T, "*")
            than_ve.data = [x(k), 0; x(k)+H_ve*sin(th(k)), H_ve*cos(th(k))];
            banh.data = [x(k)-r, r, 2*r, 2*r, 0, 360*64];
            a.data_bounds = [x(k)-0.4, -0.05; x(k)+0.4, 0.35];
            a.title.text = msprintf("t = %.2f s   theta = %.1f độ", T(k), th(k)*180/%pi);
            sleep(20);
        end
    end
end
