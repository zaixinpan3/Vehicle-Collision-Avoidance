#include "nrmm_track.h"
#include "nrmmTargetSample.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

struct nrmm_track { struct0_T state; };

nrmm_track *nrmm_track_create(void)
{
    return calloc(1, sizeof(nrmm_track));
}

void nrmm_track_destroy(nrmm_track *track)
{
    free(track);
}

int nrmm_track_update(nrmm_track *track, double time, const double position[2],
                      double ego_heading, double relative_heading,
                      double position_radius, nrmm_estimate *estimate)
{
    if (!track || !estimate || !isfinite(time) || !isfinite(ego_heading) ||
        isinf(relative_heading) || !isfinite(position_radius) || position_radius < 0 ||
        (position && (!isfinite(position[0]) || !isfinite(position[1]))))
        return -1;
    struct0_T *s = &track->state;
    if (s->detections && time < s->time) return -1;
    memset(estimate, 0, sizeof(*estimate));
    if (!s->detections && !position) return 1;
    int size[2] = { position ? 2 : 0, position ? 1 : 0 }, motion_size[2];
    double missing[2] = {0};
    nrmmTargetSample(s, time, position ? position : missing, size, ego_heading,
                     relative_heading, position_radius, estimate->motion, motion_size);
    memcpy(estimate->state, s->state, sizeof(s->state));
    memcpy(estimate->position_bounds, s->positionBounds, sizeof(estimate->position_bounds));
    estimate->initialized = s->initialized;
    estimate->motion_available = motion_size[0] * motion_size[1] == 4;
    estimate->bounds_available = 1;
    memcpy(estimate->motion_bounds, s->motionBounds, sizeof(estimate->motion_bounds));
    memcpy(estimate->component_radii, s->errorBound.targetComponents, sizeof(estimate->component_radii));
    estimate->rest_compatible = s->restCompatible;
    if (s->restCompatible)
        memcpy(estimate->rest_bounds, s->positionBounds, sizeof(estimate->rest_bounds));
    return 0;
}
