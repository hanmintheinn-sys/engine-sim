#include "sil_faults.h"
#include <math.h>

double sil_fault_orifice_mdot(double cda_m2, double p_up, double T_up,
                              double p_dn, double gamma, double R_gas) {
    if (cda_m2 <= 0.0 || p_up <= p_dn || p_up <= 1.0 || T_up <= 1.0) return 0.0;
    double pr = p_dn / p_up;
    double pr_crit = pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
    double psi;
    if (pr <= pr_crit) {
        psi = sqrt(gamma) * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    } else {
        double t1 = pow(pr, 2.0 / gamma);
        double t2 = pow(pr, (gamma + 1.0) / gamma);
        double inside = (2.0 * gamma / (gamma - 1.0)) * (t1 - t2);
        psi = inside > 0.0 ? sqrt(inside) : 0.0;
    }
    return cda_m2 * p_up / sqrt(R_gas * T_up) * psi;
}
