#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <iomanip>

using namespace std;

struct SCurve1D {
    double q0, q1, dq, sign;
    double vmax, amax, jmax;

    double Tj, Ta, Tv, T;

    SCurve1D(double q0_, double q1_, double vmax_, double amax_, double jmax_) {
        q0 = q0_;
        q1 = q1_;
        dq = q1 - q0;
        sign = (dq >= 0) ? 1.0 : -1.0;
        dq = fabs(dq);

        vmax = vmax_;
        amax = amax_;
        jmax = jmax_;

        Tj = amax / jmax;
        Ta = vmax / amax + Tj;
        Tv = max(0.0, dq / vmax - Ta);

        T = 2 * Ta + Tv;
    }

    double sample(double t) {
        t = min(max(t, 0.0), T);

        if (t < Tj) {
            return q0 + sign * (1.0/6.0 * jmax * pow(t, 3));
        }
        else if (t < Ta) {
            double dt = t - Tj;
            return q0 + sign * (
                (1.0/6.0 * jmax * pow(Tj,3)) +
                (amax * Tj * dt) +
                (0.5 * amax * pow(dt,2))
            );
        }
        else if (t < Ta + Tv) {
            double dt = t - Ta;
            return q0 + sign * (
                dq/2 - vmax * (Tv/2 - dt)
            );
        }
        else if (t < Ta + Tv + Tj) {
            double dt = t - (Ta + Tv);
            return q1 - sign * (1.0/6.0 * jmax * pow(Tj - dt, 3));
        }
        else {
            return q1;
        }
    }
};

struct SCurve7D {
    vector<SCurve1D> trajs;
    vector<double> Ts;
    double T_sync;

    SCurve7D(
        const vector<double>& q0,
        const vector<double>& q1,
        const vector<double>& vmax,
        const vector<double>& amax,
        const vector<double>& jmax
    ) {
        for (int i = 0; i < 7; i++) {
            SCurve1D t(q0[i], q1[i], vmax[i], amax[i], jmax[i]);
            trajs.push_back(t);
            Ts.push_back(t.T);
        }
        T_sync = *max_element(Ts.begin(), Ts.end());
    }

    vector<double> sample(double t) {
        vector<double> q(7);
        for (int i = 0; i < 7; i++) {
            double scale = Ts[i] / T_sync;
            q[i] = trajs[i].sample(t * scale);
        }
        return q;
    }
};

int main() {
    // =========================
    // 参数（degree单位）
    // =========================
    vector<double> q0 = {0,0,0,0,0,0,0};
    vector<double> q1 = {0,30,0,90,60,0,30};

    vector<double> vmax = {175,175,270,270,240,240,240};
    vector<double> amax = {1300,1000,2500,2500,5000,5000,5000};
    vector<double> jmax = {13000,10000,20000,20000,40000,40000,40000};

    SCurve7D traj(q0, q1, vmax, amax, jmax);

    // =========================
    // 1kHz 控制循环
    // =========================
    double dt = 0.001;
    int steps = static_cast<int>(ceil(traj.T_sync / dt));

    vector<vector<double>> qs;

    for (int i = 0; i <= steps; i++) {
        double t = i * dt;
        qs.push_back(traj.sample(t));
    }

    // =========================
    // 计算速度 & 加速度
    // =========================
    vector<vector<double>> dq, ddq;

    for (size_t i = 0; i + 1 < qs.size(); i++) {
        vector<double> v(7);
        for (int j = 0; j < 7; j++) {
            v[j] = (qs[i+1][j] - qs[i][j]) / dt;
        }
        dq.push_back(v);
    }

    for (size_t i = 0; i + 1 < dq.size(); i++) {
        vector<double> a(7);
        for (int j = 0; j < 7; j++) {
            a[j] = (dq[i+1][j] - dq[i][j]) / dt;
        }
        ddq.push_back(a);
    }

    // =========================
    // 输出整条轨迹
    // =========================
    cout << fixed << setprecision(6);
    cout << "unit: degree / degree/s / degree/s^2\n";
    cout << "T_sync=" << traj.T_sync << " s, dt=" << dt << " s, steps=" << steps << "\n\n";
    cout << "t_s\tjoint0_deg\tjoint1_deg\tjoint2_deg\tjoint3_deg\tjoint4_deg\tjoint5_deg\tjoint6_deg\n";
    for (size_t i = 0; i < qs.size(); i++) {
        cout << i * dt << "\t";
        for (int j = 0; j < 7; j++) {
            cout << qs[i][j] << "\t";
        }
        cout << endl;
    }

    // =========================
    // 计算步幅
    // =========================
    cout << "\nStep size per 1ms sample (degree, all steps):\n";
    for (size_t i = 0; i + 1 < qs.size(); i++) {
        double norm = 0;
        for (int j = 0; j < 7; j++) {
            double d = qs[i+1][j] - qs[i][j];
            norm += d*d;
        }
        norm = sqrt(norm);
        cout << norm << endl;
    }

    cout << "\nFinal point (degree):\n";
    for (int j = 0; j < 7; j++) {
        cout << qs.back()[j];
        if (j != 6) {
            cout << "\t";
        }
    }
    cout << endl;

    return 0;
}
