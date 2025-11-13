#pragma once
#include <SDL2/SDL.h>

#ifdef __cplusplus
extern "C" {
#endif

// -----------------------------------------------------------------------------
//  SimpleFFPlayer  —  public API
//  Embedded SDL + FFmpeg player: caller provides renderer / loop / window
// -----------------------------------------------------------------------------

typedef struct SimpleFFPlayer SimpleFFPlayer;

/**
 * Create a new playback instance using the supplied SDL_Renderer.
 * This does *not* take ownership of the renderer.
 */
SimpleFFPlayer *ffplayer_create(SDL_Renderer *renderer);

/**
 * Open a media file.  Starts demux/decoder threads.
 * Returns 0 on success, <0 on failure.
 */
int ffplayer_open(SimpleFFPlayer *player, const char *filename);

/**
 * Begin playback (schedules refresh, unpauses audio).
 * Returns 0 on success.
 */
int ffplayer_play(SimpleFFPlayer *player);

/**
 * Handle SDL events created by the player (FF_REFRESH_EVENT, etc.).
 * Must be called inside the app’s own SDL event loop.
 */
void ffplayer_handle_event(SimpleFFPlayer *player, const SDL_Event *event);

/**
 * Stop and release all internal resources.
 * After this call the pointer must not be reused.
 */
void ffplayer_destroy(SimpleFFPlayer *player);

SDL_Texture *ffplayer_get_texture(SimpleFFPlayer *p);

#ifdef __cplusplus
}
#endif
