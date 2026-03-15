/*
 * ============================================================
 *  Real-Time Vehicle Tracking System using GPS
 * ============================================================
 *  Description : Simulates GPS-based vehicle tracking with
 *                NMEA sentence parsing, geofencing, speed
 *                alerts, route logging, and a live dashboard.
 *  Language    : C  (C99 standard)
 *  Compiler    : GCC / Code::Blocks
 * ============================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <stdbool.h>

/* ============================================================
 *  CONSTANTS & CONFIGURATION
 * ============================================================ */
#define MAX_VEHICLES      10
#define MAX_ROUTE_POINTS  500
#define MAX_ALERTS        100
#define MAX_NAME_LEN      50
#define EARTH_RADIUS_KM   6371.0

/* Speed thresholds (km/h) */
#define SPEED_LIMIT_URBAN    60.0
#define SPEED_LIMIT_HIGHWAY 120.0
#define SPEED_CRITICAL      150.0

/* Geofence defaults (Vijayawada, AP) */
#define GEOFENCE_LAT    16.5062
#define GEOFENCE_LON    80.6480
#define GEOFENCE_RADIUS 5.0     /* km */

/* ============================================================
 *  DATA STRUCTURES
 * ============================================================ */

/* GPS coordinate */
typedef struct {
    double latitude;
    double longitude;
    double altitude;    /* metres */
    double speed;       /* km/h  */
    double heading;     /* degrees 0-360 */
    char   timestamp[20];
    bool   valid;
} GPSData;

/* Single route waypoint */
typedef struct {
    double latitude;
    double longitude;
    double speed;
    char   timestamp[20];
} RoutePoint;

/* Geofence zone */
typedef struct {
    char   name[MAX_NAME_LEN];
    double center_lat;
    double center_lon;
    double radius_km;
    bool   active;
} Geofence;

/* Alert record */
typedef struct {
    char   type[30];
    char   message[100];
    char   timestamp[20];
    double latitude;
    double longitude;
} Alert;

/* Vehicle record */
typedef struct {
    int         id;
    char        name[MAX_NAME_LEN];
    char        driver[MAX_NAME_LEN];
    char        plate[20];
    GPSData     current_gps;
    RoutePoint  route[MAX_ROUTE_POINTS];
    int         route_count;
    Alert       alerts[MAX_ALERTS];
    int         alert_count;
    Geofence    geofence;
    double      total_distance_km;
    bool        active;
    bool        inside_geofence;
} Vehicle;

/* Global fleet */
static Vehicle fleet[MAX_VEHICLES];
static int     fleet_count = 0;

/* ============================================================
 *  UTILITY FUNCTIONS
 * ============================================================ */

/* Get current time as formatted string */
void get_timestamp(char *buf, size_t size) {
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    strftime(buf, size, "%Y-%m-%d %H:%M:%S", t);
}

/* Convert decimal degrees to DMS string */
void deg_to_dms(double deg, char *buf, size_t size, bool is_lat) {
    int    d   = (int)fabs(deg);
    int    m   = (int)((fabs(deg) - d) * 60);
    double s   = ((fabs(deg) - d) * 60 - m) * 60;
    char   dir = is_lat ? (deg >= 0 ? 'N' : 'S') : (deg >= 0 ? 'E' : 'W');
    snprintf(buf, size, "%d°%02d'%05.2f\"%c", d, m, s, dir);
}

/* ============================================================
 *  HAVERSINE DISTANCE (km)
 * ============================================================ */
double haversine(double lat1, double lon1, double lat2, double lon2) {
    double dLat = (lat2 - lat1) * M_PI / 180.0;
    double dLon = (lon2 - lon1) * M_PI / 180.0;
    double a    = sin(dLat/2)*sin(dLat/2)
                + cos(lat1*M_PI/180.0)*cos(lat2*M_PI/180.0)
                * sin(dLon/2)*sin(dLon/2);
    double c    = 2 * atan2(sqrt(a), sqrt(1-a));
    return EARTH_RADIUS_KM * c;
}

/* ============================================================
 *  NMEA PARSER  (simplified $GPRMC sentence)
 *
 *  Format:
 *  $GPRMC,HHMMSS.ss,A,LLLL.LL,a,YYYYY.YY,a,x.x,x.x,DDMMYY,,*hh
 * ============================================================ */
bool parse_nmea_gprmc(const char *sentence, GPSData *gps) {
    if (!sentence || !gps) return false;
    if (strncmp(sentence, "$GPRMC", 6) != 0) return false;

    char buf[200];
    strncpy(buf, sentence, sizeof(buf) - 1);
    buf[sizeof(buf)-1] = '\0';

    char *fields[15];
    int   nf = 0;
    char *tok = strtok(buf, ",");
    while (tok && nf < 15) { fields[nf++] = tok; tok = strtok(NULL, ","); }
    if (nf < 10) return false;

    /* Validity */
    gps->valid = (fields[2][0] == 'A');
    if (!gps->valid) return false;

    /* Time: HHMMSS.ss */
    int hh = 0, mm = 0; float ss = 0;
    sscanf(fields[1], "%2d%2d%f", &hh, &mm, &ss);

    /* Latitude: DDMM.MMMMM */
    double raw_lat = atof(fields[3]);
    int    lat_d   = (int)(raw_lat / 100);
    double lat_m   = raw_lat - lat_d * 100;
    gps->latitude  = lat_d + lat_m / 60.0;
    if (fields[4][0] == 'S') gps->latitude = -gps->latitude;

    /* Longitude: DDDMM.MMMMM */
    double raw_lon = atof(fields[5]);
    int    lon_d   = (int)(raw_lon / 100);
    double lon_m   = raw_lon - lon_d * 100;
    gps->longitude = lon_d + lon_m / 60.0;
    if (fields[6][0] == 'W') gps->longitude = -gps->longitude;

    /* Speed: knots → km/h */
    gps->speed   = atof(fields[7]) * 1.852;
    gps->heading = atof(fields[8]);

    snprintf(gps->timestamp, sizeof(gps->timestamp), "%02d:%02d:%05.2f", hh, mm, ss);
    return true;
}

/* ============================================================
 *  SIMULATE GPS READING  (demo when no real hardware)
 * ============================================================ */
void simulate_gps(GPSData *gps, double base_lat, double base_lon,
                  int step, double speed_kmh) {
    /* Simple linear drift for simulation */
    gps->latitude  = base_lat  + step * 0.0005;
    gps->longitude = base_lon  + step * 0.0007;
    gps->speed     = speed_kmh + (rand() % 10 - 5); /* ±5 km/h noise */
    if (gps->speed < 0) gps->speed = 0;
    gps->heading   = 45.0 + (rand() % 20 - 10);
    gps->altitude  = 15.0 + (rand() % 5);
    gps->valid     = true;
    get_timestamp(gps->timestamp, sizeof(gps->timestamp));
}

/* ============================================================
 *  ALERT MANAGEMENT
 * ============================================================ */
void add_alert(Vehicle *v, const char *type, const char *msg) {
    if (!v || v->alert_count >= MAX_ALERTS) return;
    Alert *a = &v->alerts[v->alert_count++];
    strncpy(a->type,    type, sizeof(a->type) - 1);
    strncpy(a->message, msg,  sizeof(a->message) - 1);
    a->latitude  = v->current_gps.latitude;
    a->longitude = v->current_gps.longitude;
    get_timestamp(a->timestamp, sizeof(a->timestamp));
    printf("  [!] ALERT  %-15s : %s\n", type, msg);
}

/* ============================================================
 *  SPEED ANALYSIS
 * ============================================================ */
void check_speed(Vehicle *v) {
    double spd = v->current_gps.speed;
    char   msg[100];

    if (spd >= SPEED_CRITICAL) {
        snprintf(msg, sizeof(msg), "CRITICAL speed %.1f km/h — vehicle %s", spd, v->plate);
        add_alert(v, "CRITICAL_SPEED", msg);
    } else if (spd >= SPEED_LIMIT_HIGHWAY) {
        snprintf(msg, sizeof(msg), "Highway limit exceeded: %.1f km/h (limit %g)", spd, SPEED_LIMIT_HIGHWAY);
        add_alert(v, "OVERSPEED_HWY", msg);
    } else if (spd >= SPEED_LIMIT_URBAN) {
        snprintf(msg, sizeof(msg), "Urban limit exceeded: %.1f km/h (limit %g)", spd, SPEED_LIMIT_URBAN);
        add_alert(v, "OVERSPEED_URBAN", msg);
    }
}

/* ============================================================
 *  GEOFENCE CHECK
 * ============================================================ */
void check_geofence(Vehicle *v) {
    if (!v->geofence.active) return;

    double dist = haversine(v->current_gps.latitude,  v->current_gps.longitude,
                            v->geofence.center_lat,    v->geofence.center_lon);
    bool   now_inside = (dist <= v->geofence.radius_km);
    char   msg[120];

    if (!v->inside_geofence && now_inside) {
        snprintf(msg, sizeof(msg), "Vehicle %s ENTERED zone '%s'",
                 v->plate, v->geofence.name);
        add_alert(v, "GEOFENCE_ENTER", msg);
    } else if (v->inside_geofence && !now_inside) {
        snprintf(msg, sizeof(msg), "Vehicle %s EXITED zone '%s' (%.2f km from centre)",
                 v->plate, v->geofence.name, dist);
        add_alert(v, "GEOFENCE_EXIT", msg);
    }
    v->inside_geofence = now_inside;
}

/* ============================================================
 *  UPDATE VEHICLE POSITION
 * ============================================================ */
void update_vehicle_position(Vehicle *v, GPSData *gps) {
    if (!v || !gps || !gps->valid) return;

    /* Accumulate distance */
    if (v->route_count > 0) {
        RoutePoint *prev = &v->route[v->route_count - 1];
        v->total_distance_km += haversine(prev->latitude, prev->longitude,
                                          gps->latitude,  gps->longitude);
    }

    /* Save to route */
    if (v->route_count < MAX_ROUTE_POINTS) {
        RoutePoint *rp = &v->route[v->route_count++];
        rp->latitude  = gps->latitude;
        rp->longitude = gps->longitude;
        rp->speed     = gps->speed;
        strncpy(rp->timestamp, gps->timestamp, sizeof(rp->timestamp) - 1);
    }

    v->current_gps = *gps;
    check_speed(v);
    check_geofence(v);
}

/* ============================================================
 *  VEHICLE MANAGEMENT
 * ============================================================ */
int add_vehicle(const char *name, const char *driver, const char *plate,
                double fence_lat, double fence_lon, double fence_radius) {
    if (fleet_count >= MAX_VEHICLES) {
        printf("Fleet is full (max %d vehicles).\n", MAX_VEHICLES);
        return -1;
    }
    Vehicle *v = &fleet[fleet_count];
    memset(v, 0, sizeof(Vehicle));

    v->id = fleet_count + 1;
    strncpy(v->name,   name,   sizeof(v->name)   - 1);
    strncpy(v->driver, driver, sizeof(v->driver) - 1);
    strncpy(v->plate,  plate,  sizeof(v->plate)  - 1);
    v->active = true;

    /* Geofence */
    snprintf(v->geofence.name, sizeof(v->geofence.name), "Zone_%s", plate);
    v->geofence.center_lat  = fence_lat;
    v->geofence.center_lon  = fence_lon;
    v->geofence.radius_km   = fence_radius;
    v->geofence.active      = true;
    v->inside_geofence      = true;

    return fleet_count++;
}

/* ============================================================
 *  DISPLAY FUNCTIONS
 * ============================================================ */
void print_separator(char ch, int len) {
    for (int i = 0; i < len; i++) putchar(ch);
    putchar('\n');
}

void display_vehicle_dashboard(const Vehicle *v) {
    char lat_buf[30], lon_buf[30];
    deg_to_dms(v->current_gps.latitude,  lat_buf, sizeof(lat_buf), true);
    deg_to_dms(v->current_gps.longitude, lon_buf, sizeof(lon_buf), false);

    print_separator('=', 60);
    printf("  VEHICLE DASHBOARD  —  %s  [%s]\n", v->name, v->plate);
    print_separator('=', 60);
    printf("  Driver           : %s\n",      v->driver);
    printf("  Status           : %s\n",      v->active ? "ACTIVE" : "INACTIVE");
    printf("  GPS Valid        : %s\n",      v->current_gps.valid ? "YES" : "NO");
    printf("  Timestamp        : %s\n",      v->current_gps.timestamp);
    printf("  Latitude         : %10.6f  (%s)\n", v->current_gps.latitude,  lat_buf);
    printf("  Longitude        : %10.6f  (%s)\n", v->current_gps.longitude, lon_buf);
    printf("  Altitude         : %.1f m\n",  v->current_gps.altitude);
    printf("  Speed            : %.1f km/h\n", v->current_gps.speed);
    printf("  Heading          : %.1f deg\n", v->current_gps.heading);
    printf("  Total Distance   : %.3f km\n", v->total_distance_km);
    printf("  Route Points     : %d\n",      v->route_count);
    printf("  Active Alerts    : %d\n",      v->alert_count);
    printf("  Geofence Zone    : %s  (%.2f km radius) — %s\n",
           v->geofence.name,
           v->geofence.radius_km,
           v->inside_geofence ? "INSIDE" : "OUTSIDE");
    print_separator('-', 60);
}

void display_fleet_summary(void) {
    print_separator('=', 70);
    printf("  FLEET TRACKING DASHBOARD  —  %d vehicle(s)\n", fleet_count);
    print_separator('=', 70);
    printf("  %-4s %-16s %-12s %-10s %-10s %-8s\n",
           "ID", "Vehicle", "Plate", "Lat", "Lon", "Speed");
    print_separator('-', 70);
    for (int i = 0; i < fleet_count; i++) {
        const Vehicle *v = &fleet[i];
        printf("  %-4d %-16s %-12s %-10.5f %-10.5f %-8.1f\n",
               v->id, v->name, v->plate,
               v->current_gps.latitude,
               v->current_gps.longitude,
               v->current_gps.speed);
    }
    print_separator('=', 70);
}

void display_route_log(const Vehicle *v, int max_points) {
    printf("\n  ROUTE LOG — %s (%s)\n", v->name, v->plate);
    print_separator('-', 60);
    printf("  %-4s  %-10s  %-10s  %-8s  %-19s\n",
           "#", "Latitude", "Longitude", "Spd(kph)", "Timestamp");
    print_separator('-', 60);
    int start = (v->route_count > max_points) ? v->route_count - max_points : 0;
    for (int i = start; i < v->route_count; i++) {
        const RoutePoint *rp = &v->route[i];
        printf("  %-4d  %-10.5f  %-10.5f  %-8.1f  %s\n",
               i + 1, rp->latitude, rp->longitude, rp->speed, rp->timestamp);
    }
}

void display_alerts(const Vehicle *v) {
    if (v->alert_count == 0) {
        printf("  No alerts for %s.\n", v->name);
        return;
    }
    printf("\n  ALERTS — %s\n", v->name);
    print_separator('-', 60);
    for (int i = 0; i < v->alert_count; i++) {
        const Alert *a = &v->alerts[i];
        printf("  [%d] %-18s %s\n      @ (%.5f, %.5f) on %s\n",
               i + 1, a->type, a->message,
               a->latitude, a->longitude, a->timestamp);
    }
}

/* ============================================================
 *  STATISTICS
 * ============================================================ */
void compute_statistics(const Vehicle *v) {
    if (v->route_count == 0) { printf("  No route data.\n"); return; }

    double max_spd = 0, min_spd = 1e9, sum_spd = 0;
    for (int i = 0; i < v->route_count; i++) {
        double s = v->route[i].speed;
        if (s > max_spd) max_spd = s;
        if (s < min_spd) min_spd = s;
        sum_spd += s;
    }
    double avg_spd = sum_spd / v->route_count;

    printf("\n  STATISTICS — %s (%s)\n", v->name, v->plate);
    print_separator('-', 50);
    printf("  Total Distance  : %.3f km\n",  v->total_distance_km);
    printf("  Waypoints       : %d\n",        v->route_count);
    printf("  Max Speed       : %.1f km/h\n", max_spd);
    printf("  Min Speed       : %.1f km/h\n", min_spd);
    printf("  Avg Speed       : %.1f km/h\n", avg_spd);
    printf("  Total Alerts    : %d\n",         v->alert_count);
    print_separator('-', 50);
}

/* ============================================================
 *  NMEA DEMO — parse a set of sample sentences
 * ============================================================ */
void demo_nmea_parsing(void) {
    printf("\n");
    print_separator('=', 60);
    printf("  NMEA $GPRMC SENTENCE PARSING DEMO\n");
    print_separator('=', 60);

    const char *samples[] = {
        "$GPRMC,123519,A,1630.372,N,08038.880,E,022.4,084.4,230325,003.1,W*6A",
        "$GPRMC,130000,A,1630.672,N,08039.120,E,045.2,090.0,230325,003.1,W*6B",
        "$GPRMC,130500,A,1631.002,N,08039.480,E,068.0,092.0,230325,003.1,W*6C",
        "$GPRMC,131000,A,1631.500,N,08040.000,E,095.5,088.5,230325,003.1,W*6D",
    };
    int n = sizeof(samples) / sizeof(samples[0]);

    for (int i = 0; i < n; i++) {
        GPSData gps = {0};
        printf("\n  Input  : %s\n", samples[i]);
        if (parse_nmea_gprmc(samples[i], &gps)) {
            printf("  Result : Lat=%.5f  Lon=%.5f  Speed=%.1f km/h  Hdg=%.1f  Time=%s\n",
                   gps.latitude, gps.longitude, gps.speed, gps.heading, gps.timestamp);
        } else {
            printf("  Result : Parse failed or invalid fix\n");
        }
    }
}

/* ============================================================
 *  INTERACTIVE MENU
 * ============================================================ */
void interactive_menu(void) {
    int choice;
    char plate[20];

    while (1) {
        printf("\n");
        print_separator('=', 50);
        printf("  VEHICLE TRACKING SYSTEM — MAIN MENU\n");
        print_separator('=', 50);
        printf("  1. Fleet Summary\n");
        printf("  2. Vehicle Dashboard (by plate)\n");
        printf("  3. View Route Log\n");
        printf("  4. View Alerts\n");
        printf("  5. Vehicle Statistics\n");
        printf("  6. Simulate GPS Update\n");
        printf("  7. NMEA Parsing Demo\n");
        printf("  0. Exit\n");
        print_separator('-', 50);
        printf("  Enter choice: ");
        if (scanf("%d", &choice) != 1) break;

        if (choice == 0) { printf("  Exiting... Goodbye!\n"); break; }

        Vehicle *v = NULL;

        if (choice >= 2 && choice <= 6) {
            printf("  Enter vehicle plate: ");
            scanf("%s", plate);
            for (int i = 0; i < fleet_count; i++) {
                if (strcmp(fleet[i].plate, plate) == 0) { v = &fleet[i]; break; }
            }
            if (!v) { printf("  Vehicle '%s' not found.\n", plate); continue; }
        }

        switch (choice) {
            case 1: display_fleet_summary(); break;
            case 2: display_vehicle_dashboard(v); break;
            case 3: display_route_log(v, 20); break;
            case 4: display_alerts(v); break;
            case 5: compute_statistics(v); break;
            case 6: {
                static int sim_step = 0;
                GPSData gps = {0};
                simulate_gps(&gps, v->current_gps.latitude,
                             v->current_gps.longitude, ++sim_step, 55.0);
                update_vehicle_position(v, &gps);
                printf("  GPS updated: (%.5f, %.5f) @ %.1f km/h\n",
                       gps.latitude, gps.longitude, gps.speed);
                break;
            }
            case 7: demo_nmea_parsing(); break;
            default: printf("  Invalid choice.\n");
        }
    }
}

/* ============================================================
 *  MAIN
 * ============================================================ */
int main(void) {
    srand((unsigned)time(NULL));

    printf("\n");
    print_separator('=', 60);
    printf("  REAL-TIME VEHICLE TRACKING SYSTEM USING GPS\n");
    print_separator('=', 60);
    printf("\n");

    /* ---- Register fleet ---- */
    int idx;

    idx = add_vehicle("Ambulance-01", "Ravi Kumar",    "AP28AB1234",
                      GEOFENCE_LAT, GEOFENCE_LON, GEOFENCE_RADIUS);
    idx = add_vehicle("School Bus",   "Lakshmi Devi",  "AP28CD5678",
                      16.5080, 80.6500, 3.0);
    idx = add_vehicle("Cargo Truck",  "Suresh Babu",   "AP28EF9012",
                      16.5100, 80.6550, 8.0);

    /* ---- Simulate initial GPS positions ---- */
    printf("  Initialising GPS positions for fleet...\n\n");

    /* Ambulance — normal speed */
    for (int i = 0; i < 5; i++) {
        GPSData gps = {0};
        simulate_gps(&gps, GEOFENCE_LAT, GEOFENCE_LON, i, 45.0);
        update_vehicle_position(&fleet[0], &gps);
    }

    /* School bus — over urban limit (triggers alert) */
    for (int i = 0; i < 5; i++) {
        GPSData gps = {0};
        simulate_gps(&gps, 16.5080, 80.6500, i, 75.0);
        update_vehicle_position(&fleet[1], &gps);
    }

    /* Cargo truck — exits geofence (triggers alert) */
    for (int i = 0; i < 8; i++) {
        GPSData gps = {0};
        simulate_gps(&gps, 16.5100, 80.6550, i * 3, 55.0);
        update_vehicle_position(&fleet[2], &gps);
    }

    /* ---- Print full dashboard for each vehicle ---- */
    printf("\n");
    for (int i = 0; i < fleet_count; i++) {
        display_vehicle_dashboard(&fleet[i]);
        compute_statistics(&fleet[i]);
        display_alerts(&fleet[i]);
    }

    /* ---- NMEA Demo ---- */
    demo_nmea_parsing();

    /* ---- Interactive Menu ---- */
    printf("\n");
    print_separator('=', 60);
    printf("  Entering interactive mode...\n");
    print_separator('=', 60);
    interactive_menu();

    return 0;
}
