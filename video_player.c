#include "video_player.h"

#include <SDL2/SDL_audio.h>
#include <SDL2/SDL_error.h>
#include <SDL2/SDL_events.h>
#include <SDL2/SDL_mutex.h>
#include <SDL2/SDL_pixels.h>
#include <SDL2/SDL_rect.h>
#include <SDL2/SDL_render.h>
#include <SDL2/SDL_timer.h>
#include <libavcodec/avcodec.h>
#include <libavcodec/codec.h>
#include <libavcodec/codec_par.h>
#include <libavcodec/packet.h>
#include <libavformat/avformat.h>
#include <libavformat/avio.h>
#include <libavutil/avutil.h>
#include <libavutil/buffer.h>
#include <libavutil/dict.h>
#include <libavutil/error.h>
#include <libavutil/fifo.h>
#include <libavutil/frame.h>
#include <libavutil/imgutils.h>
#include <libavutil/mem.h>
#include <libavutil/pixfmt.h>
#include <libavutil/rational.h>
#include <libavutil/samplefmt.h>
#include <libavutil/time.h>
#include <libswresample/swresample.h>
#include <libswscale/swscale.h>

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
//  Constants and Macros
// ============================================================================

#define SDL_AUDIO_BUFFER_SIZE 1024
#define MAX_AUDIO_FRAME_SIZE 192000
#define VIDEO_PICTURE_QUEUE_SIZE 1
#define MAX_AUDIOQ_SIZE (5 * 16 * 1024)
#define MAX_VIDEOQ_SIZE (5 * 256 * 1024)

#define FF_ALLOC_EVENT (SDL_USEREVENT)
#define FF_REFRESH_EVENT (SDL_USEREVENT + 1)
#define FF_QUIT_EVENT (SDL_USEREVENT + 2)
#define FF_RESIZE_EVENT (SDL_USEREVENT + 3)

#define AV_SYNC_THRESHOLD 0.01
#define AV_NOSYNC_THRESHOLD 10.0
#define SAMPLE_CORRECTION_PERCENT_MAX 10
#define AUDIO_DIFF_AVG_NB 20

enum { AV_SYNC_AUDIO_MASTER, AV_SYNC_VIDEO_MASTER, AV_SYNC_EXTERNAL_MASTER };

#define DEFAULT_AV_SYNC_TYPE AV_SYNC_VIDEO_MASTER

// ============================================================================
//  Structures
// ============================================================================

typedef struct PacketQueue {
  AVFifo *fifo;
  int size;
  SDL_mutex *mutex;
  SDL_cond *cond;
} PacketQueue;

typedef struct VideoPicture {
  AVFrame *pFrameYUV;
  int width, height;
  int allocated;
  double pts;
} VideoPicture;

struct SimpleFFPlayer {
  AVFormatContext *pFormatCtx;
  int videoStream, audioStream;
  AVStream *audio_st;
  AVCodecContext *audio_ctx;
  PacketQueue audioq;
  uint8_t audio_buf[(MAX_AUDIO_FRAME_SIZE * 3) / 2];
  unsigned int audio_buf_size;
  unsigned int audio_buf_index;
  AVFrame *audio_frame;
  AVPacket audio_pkt;
  AVStream *video_st;
  AVCodecContext *video_ctx;
  PacketQueue videoq;

  VideoPicture pictq[VIDEO_PICTURE_QUEUE_SIZE];
  int pictq_size, pictq_rindex, pictq_windex;
  SDL_mutex *pictq_mutex;
  SDL_cond *pictq_cond;

  SDL_Thread *parse_tid;
  SDL_Thread *video_tid;

  SDL_Renderer *renderer;
  SDL_Texture *texture;

  char filename[1024];
  int quit;

  double video_clock;
  double audio_clock;
  double frame_timer;
  double frame_last_pts;
  double frame_last_delay;

  double video_current_pts;
  int64_t video_current_pts_time;
  int av_sync_type;
  double audio_diff_cum;
  double audio_diff_avg_coef;
  double audio_diff_threshold;
  int audio_diff_avg_count;

  struct SwsContext *sws_ctx;
  struct SwrContext *swr_ctx;
};

// ============================================================================
//  Packet Queue
// ============================================================================

static void packet_queue_init(PacketQueue *q) {
  q->fifo = av_fifo_alloc2(16, sizeof(AVPacket), AV_FIFO_FLAG_AUTO_GROW);
  q->mutex = SDL_CreateMutex();
  q->cond = SDL_CreateCond();
  q->size = 0;
}

static int packet_queue_put(PacketQueue *q, const AVPacket *pkt) {
  SDL_LockMutex(q->mutex);
  AVPacket copy;
  av_packet_ref(&copy, pkt);
  av_fifo_write(q->fifo, &copy, 1);
  q->size += copy.size;
  SDL_CondSignal(q->cond);
  SDL_UnlockMutex(q->mutex);
  return 0;
}

static int packet_queue_get(PacketQueue *q, AVPacket *pkt, int block,
                            int *quit) {
  int ret = 0;
  SDL_LockMutex(q->mutex);
  for (;;) {
    if (*quit) {
      ret = -1;
      break;
    }
    if (av_fifo_can_read(q->fifo) > 0) {
      av_fifo_read(q->fifo, pkt, 1);
      q->size -= pkt->size;
      ret = 1;
      break;
    } else if (!block) {
      ret = 0;
      break;
    } else {
      SDL_CondWait(q->cond, q->mutex);
    }
  }
  SDL_UnlockMutex(q->mutex);
  return ret;
}

// ============================================================================
//  Clock helpers
// ============================================================================

static double get_audio_clock(SimpleFFPlayer *is) {
  double pts = is->audio_clock;
  int hw_buf_size = is->audio_buf_size - is->audio_buf_index;
  int bytes_per_sec = 0;
  int n = 2 * is->audio_st->codecpar->ch_layout.nb_channels;
  if (is->audio_st)
    bytes_per_sec = is->audio_st->codecpar->sample_rate * n;
  if (bytes_per_sec)
    pts -= (double)hw_buf_size / bytes_per_sec;
  return pts;
}

static double get_video_clock(SimpleFFPlayer *is) {
  double delta = (av_gettime() - is->video_current_pts_time) / 1000000.0;
  return is->video_current_pts + delta;
}

static double get_master_clock(SimpleFFPlayer *is) {
  if (is->av_sync_type == AV_SYNC_VIDEO_MASTER)
    return get_video_clock(is);
  else if (is->av_sync_type == AV_SYNC_AUDIO_MASTER)
    return get_audio_clock(is);
  else
    return av_gettime() / 1000000.0;
}

// ============================================================================
//  Audio decoding / synchronization
// ============================================================================

static double synchronize_audio(SimpleFFPlayer *is, short *samples,
                                int samples_size, double pts) {
  int n;
  double ref_clock;
  n = 2 * is->audio_st->codecpar->ch_layout.nb_channels;
  if (is->av_sync_type != AV_SYNC_AUDIO_MASTER) {
    double diff, avg_diff;
    int wanted_size, min_size, max_size;

    ref_clock = get_master_clock(is);
    diff = get_audio_clock(is) - ref_clock;

    if (fabs(diff) < AV_NOSYNC_THRESHOLD) {
      is->audio_diff_cum = diff + is->audio_diff_avg_coef * is->audio_diff_cum;
      if (is->audio_diff_avg_count < AUDIO_DIFF_AVG_NB)
        is->audio_diff_avg_count++;
      else {
        avg_diff = is->audio_diff_cum * (1.0 - is->audio_diff_avg_coef);
        if (fabs(avg_diff) >= is->audio_diff_threshold) {
          wanted_size = samples_size +
                        ((int)(diff * is->audio_st->codecpar->sample_rate) * n);
          min_size = samples_size * (100 - SAMPLE_CORRECTION_PERCENT_MAX) / 100;
          max_size = samples_size * (100 + SAMPLE_CORRECTION_PERCENT_MAX) / 100;
          if (wanted_size < min_size)
            wanted_size = min_size;
          if (wanted_size > max_size)
            wanted_size = max_size;
          if (wanted_size < samples_size)
            samples_size = wanted_size;
          else if (wanted_size > samples_size) {
            uint8_t *samples_end = (uint8_t *)samples + samples_size - n;
            uint8_t *q = samples_end + n;
            int nb = wanted_size - samples_size;
            while (nb > 0) {
              memcpy(q, samples_end, n);
              q += n;
              nb -= n;
            }
            samples_size = wanted_size;
          }
        }
      }
    } else {
      is->audio_diff_avg_count = 0;
      is->audio_diff_cum = 0;
    }
  }
  return samples_size;
}

// ---------- audio_decode_frame ----------

static int audio_decode_frame(SimpleFFPlayer *is, uint8_t *audio_buf,
                              int buf_size, double *pts_ptr) {
  static AVPacket pkt;
  int ret, data_size;
  if (!is->audio_frame)
    is->audio_frame = av_frame_alloc();

  for (;;) {
    ret = avcodec_receive_frame(is->audio_ctx, is->audio_frame);
    if (ret == 0) {
      int nb_channels = is->audio_ctx->ch_layout.nb_channels;
      int dst_nb_samples = av_rescale_rnd(
          swr_get_delay(is->swr_ctx, is->audio_ctx->sample_rate) +
              is->audio_frame->nb_samples,
          is->audio_ctx->sample_rate, is->audio_ctx->sample_rate, AV_ROUND_UP);

      uint8_t *out_planes[1] = {audio_buf};
      int converted = swr_convert(is->swr_ctx, out_planes, dst_nb_samples,
                                  (const uint8_t **)is->audio_frame->data,
                                  is->audio_frame->nb_samples);

      if (converted < 0)
        return -1;

      data_size =
          converted * nb_channels * av_get_bytes_per_sample(AV_SAMPLE_FMT_S16);

      *pts_ptr = is->audio_clock;
      int n = 2 * nb_channels;
      is->audio_clock +=
          (double)data_size / (double)(n * is->audio_st->codecpar->sample_rate);
      return data_size;
    }
    if (ret == AVERROR(EAGAIN)) {
      if (pkt.data)
        av_packet_unref(&pkt);
      if (packet_queue_get(&is->audioq, &pkt, 1, &is->quit) < 0)
        return -1;
      if (pkt.pts != AV_NOPTS_VALUE)
        is->audio_clock = av_q2d(is->audio_st->time_base) * pkt.pts;
      if (avcodec_send_packet(is->audio_ctx, &pkt) < 0)
        continue;
    } else
      return -1;
  }
}

// ---------- audio_callback ----------

static void audio_callback(void *userdata, Uint8 *stream, int len) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)userdata;
  int len1, audio_size;
  static uint8_t audio_buf[(MAX_AUDIO_FRAME_SIZE * 3) / 2];
  static unsigned int audio_buf_size = 0;
  static unsigned int audio_buf_index = 0;
  double pts;

  while (len > 0) {
    if (audio_buf_index >= audio_buf_size) {
      audio_size = audio_decode_frame(is, audio_buf, sizeof(audio_buf), &pts);
      if (audio_size < 0) {
        audio_buf_size = 1024;
        memset(audio_buf, 0, audio_buf_size);
      } else {
        audio_size =
            synchronize_audio(is, (int16_t *)is->audio_buf, audio_size, pts);
        audio_buf_size = audio_size;
      }
      audio_buf_index = 0;
    }
    len1 = audio_buf_size - audio_buf_index;
    if (len1 > len)
      len1 = len;
    memcpy(stream, audio_buf + audio_buf_index, len1);
    len -= len1;
    stream += len1;
    audio_buf_index += len1;
  }
}
// ============================================================================
//  Video synchronization and display
// ============================================================================

static double synchronize_video(SimpleFFPlayer *is, AVFrame *src_frame,
                                double pts) {
  double frame_delay;
  if (pts != 0)
    is->video_clock = pts;
  else
    pts = is->video_clock;

  frame_delay = av_q2d(is->video_ctx->time_base);
  frame_delay += src_frame->repeat_pict * (frame_delay * 0.5);
  is->video_clock += frame_delay;
  return pts;
}

static Uint32 sdl_refresh_timer_cb(Uint32 interval, void *opaque) {
  SDL_Event event;
  event.type = FF_REFRESH_EVENT;
  event.user.data1 = opaque;
  SDL_PushEvent(&event);
  return 0;
}

static void schedule_refresh(SimpleFFPlayer *is, int delay) {
  SDL_AddTimer(delay, sdl_refresh_timer_cb, is);
}

static void video_display(SimpleFFPlayer *is) {
  VideoPicture *vp = &is->pictq[is->pictq_rindex];
  if (!vp->pFrameYUV)
    return;
  // SDL_Rect rect;
  // SDL_GetRendererOutputSize(is->renderer, &rect.w, &rect.h);
  // rect.x = rect.y = 0;
  SDL_UpdateTexture(is->texture, NULL, vp->pFrameYUV->data[0],
                    vp->pFrameYUV->linesize[0]);
  // SDL_RenderClear(is->renderer);
  // SDL_RenderCopy(is->renderer, is->texture, NULL, &rect);
  // SDL_RenderPresent(is->renderer);
}

static void video_refresh_timer(void *userdata) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)userdata;
  VideoPicture *vp;
  double actual_delay, delay, sync_threshold, ref_clock, diff;

  if (is->video_st) {
    if (is->pictq_size == 0) {
      schedule_refresh(is, 1);
    } else {
      vp = &is->pictq[is->pictq_rindex];
      is->video_current_pts = vp->pts;
      is->video_current_pts_time = av_gettime();

      delay = vp->pts - is->frame_last_pts;
      if (delay <= 0 || delay >= 1.0)
        delay = is->frame_last_delay;
      is->frame_last_delay = delay;
      is->frame_last_pts = vp->pts;

      if (is->av_sync_type != AV_SYNC_VIDEO_MASTER) {
        ref_clock = get_master_clock(is);
        diff = vp->pts - ref_clock;
        sync_threshold =
            (delay > AV_SYNC_THRESHOLD ? delay : AV_SYNC_THRESHOLD);
        if (fabs(diff) < AV_NOSYNC_THRESHOLD) {
          if (diff <= -sync_threshold)
            delay = 0;
          else if (diff >= sync_threshold)
            delay = 2 * delay;
        }
      }

      is->frame_timer += delay;
      actual_delay = is->frame_timer - (av_gettime() / 1000000.0);
      if (actual_delay < 0.010)
        actual_delay = 0.010;
      schedule_refresh(is, (int)(actual_delay * 1000 + 0.5));

      video_display(is);

      if (++is->pictq_rindex == VIDEO_PICTURE_QUEUE_SIZE)
        is->pictq_rindex = 0;
      SDL_LockMutex(is->pictq_mutex);
      is->pictq_size--;
      SDL_CondSignal(is->pictq_cond);
      SDL_UnlockMutex(is->pictq_mutex);
    }
  } else
    schedule_refresh(is, 100);
}

static void setup_renderer(void *userdata) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)userdata;

  if (is->texture)
    SDL_DestroyTexture(is->texture);

  is->texture = SDL_CreateTexture(is->renderer, SDL_PIXELFORMAT_IYUV,
                                  SDL_TEXTUREACCESS_STREAMING,
                                  is->video_ctx->width, is->video_ctx->height);
  if (!is->texture) {
    fprintf(stderr, "SDL: could not create texture - %s\n", SDL_GetError());
    return;
  }

  SDL_LockMutex(is->pictq_mutex);
  SDL_CondSignal(is->pictq_cond);
  SDL_UnlockMutex(is->pictq_mutex);
}

static void alloc_picture(void *userdata) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)userdata;
  VideoPicture *vp = &is->pictq[is->pictq_windex];
  if (vp->pFrameYUV)
    av_frame_free(&vp->pFrameYUV);

  vp->width = is->video_ctx->width;
  vp->height = is->video_ctx->height;
  vp->pFrameYUV = av_frame_alloc();

  int numBytes =
      av_image_get_buffer_size(AV_PIX_FMT_YUV420P, vp->width, vp->height, 1);
  uint8_t *buffer = av_malloc(numBytes);
  av_image_fill_arrays(vp->pFrameYUV->data, vp->pFrameYUV->linesize, buffer,
                       AV_PIX_FMT_YUV420P, vp->width, vp->height, 1);

  SDL_LockMutex(is->pictq_mutex);
  vp->allocated = 1;
  SDL_CondSignal(is->pictq_cond);
  SDL_UnlockMutex(is->pictq_mutex);
}

static int queue_picture(SimpleFFPlayer *is, AVFrame *pFrame, double pts) {
  VideoPicture *vp;
  SDL_LockMutex(is->pictq_mutex);
  while (is->pictq_size >= VIDEO_PICTURE_QUEUE_SIZE && !is->quit)
    SDL_CondWait(is->pictq_cond, is->pictq_mutex);
  SDL_UnlockMutex(is->pictq_mutex);
  if (is->quit)
    return -1;

  vp = &is->pictq[is->pictq_windex];
  int codec_w = is->video_ctx->width;
  int codec_h = is->video_ctx->height;
  if (!vp->pFrameYUV || vp->width != codec_w || vp->height != codec_h) {
    SDL_Event event;
    vp->allocated = 0;
    event.type = FF_ALLOC_EVENT;
    event.user.data1 = is;
    SDL_PushEvent(&event);

    SDL_LockMutex(is->pictq_mutex);
    while (!vp->allocated && !is->quit)
      SDL_CondWait(is->pictq_cond, is->pictq_mutex);
    SDL_UnlockMutex(is->pictq_mutex);
    if (is->quit)
      return -1;
  }

  if (vp->pFrameYUV) {
    sws_scale(is->sws_ctx, (uint8_t const *const *)pFrame->data,
              pFrame->linesize, 0, codec_h, vp->pFrameYUV->data,
              vp->pFrameYUV->linesize);
    vp->pts = pts;
    if (++is->pictq_windex == VIDEO_PICTURE_QUEUE_SIZE)
      is->pictq_windex = 0;
    SDL_LockMutex(is->pictq_mutex);
    is->pictq_size++;
    SDL_UnlockMutex(is->pictq_mutex);
  }
  return 0;
}

static int video_thread(void *arg) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)arg;
  AVPacket pkt1, *packet = &pkt1;
  AVFrame *pFrame = av_frame_alloc();

  for (;;) {
    if (packet_queue_get(&is->videoq, packet, 1, &is->quit) < 0)
      break;
    int ret = avcodec_send_packet(is->video_ctx, packet);
    av_packet_unref(packet);
    if (ret < 0)
      continue;

    while (ret >= 0) {
      ret = avcodec_receive_frame(is->video_ctx, pFrame);
      if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF)
        break;
      else if (ret < 0)
        break;
      double pts = pFrame->pts != AV_NOPTS_VALUE
                       ? pFrame->pts * av_q2d(is->video_st->time_base)
                       : 0;
      pts = synchronize_video(is, pFrame, pts);
      if (queue_picture(is, pFrame, pts) < 0)
        break;
    }
  }
  av_frame_free(&pFrame);
  return 0;
}

// ============================================================================
//  Stream component open
// ============================================================================

static int stream_component_open(SimpleFFPlayer *is, int stream_index) {
  AVFormatContext *pFormatCtx = is->pFormatCtx;
  AVCodecContext *codecCtx;
  const AVCodec *codec;
  SDL_AudioSpec wanted_spec, spec;

  if (stream_index < 0 || stream_index >= (int)pFormatCtx->nb_streams)
    return -1;

  codec = avcodec_find_decoder(
      pFormatCtx->streams[stream_index]->codecpar->codec_id);
  if (!codec) {
    fprintf(stderr, "Unsupported codec\n");
    return -1;
  }

  codecCtx = avcodec_alloc_context3(codec);
  if (avcodec_parameters_to_context(
          codecCtx, pFormatCtx->streams[stream_index]->codecpar) < 0)
    return -1;

  if (avcodec_open2(codecCtx, codec, NULL) < 0)
    return -1;

  if (codecCtx->codec_type == AVMEDIA_TYPE_AUDIO) {
    is->audioStream = stream_index;
    is->audio_st = pFormatCtx->streams[stream_index];
    is->audio_ctx = codecCtx;
    packet_queue_init(&is->audioq);
    SDL_zero(wanted_spec);
    wanted_spec.freq = codecCtx->sample_rate;
    wanted_spec.format = AUDIO_S16SYS;
    wanted_spec.channels = codecCtx->ch_layout.nb_channels;
    wanted_spec.samples = SDL_AUDIO_BUFFER_SIZE;
    wanted_spec.callback = audio_callback;
    wanted_spec.userdata = is;
    if (SDL_OpenAudio(&wanted_spec, &spec) < 0) {
      fprintf(stderr, "SDL_OpenAudio: %s\n", SDL_GetError());
      return -1;
    }
    if (swr_alloc_set_opts2(&is->swr_ctx, &codecCtx->ch_layout,
                            AV_SAMPLE_FMT_S16, codecCtx->sample_rate,
                            &codecCtx->ch_layout, codecCtx->sample_fmt,
                            codecCtx->sample_rate, 0, NULL) < 0)
      return -1;
    if (swr_init(is->swr_ctx) < 0)
      return -1;
    SDL_PauseAudio(0);
  }

  if (codecCtx->codec_type == AVMEDIA_TYPE_VIDEO) {
    is->videoStream = stream_index;
    is->video_st = pFormatCtx->streams[stream_index];
    is->video_ctx = codecCtx;
    is->frame_timer = av_gettime() / 1000000.0;
    is->frame_last_delay = 40e-3;
    is->video_current_pts_time = av_gettime();
    packet_queue_init(&is->videoq);
    is->sws_ctx = sws_getContext(
        is->video_st->codecpar->width, is->video_st->codecpar->height,
        codecCtx->pix_fmt, is->video_st->codecpar->width,
        is->video_st->codecpar->height, AV_PIX_FMT_YUV420P, SWS_BILINEAR, NULL,
        NULL, NULL);
    SDL_Event event;
    event.type = FF_RESIZE_EVENT;
    event.user.data1 = is;
    SDL_PushEvent(&event);

    SDL_LockMutex(is->pictq_mutex);
    while (!is->texture && !is->quit)
      SDL_CondWait(is->pictq_cond, is->pictq_mutex);
    SDL_UnlockMutex(is->pictq_mutex);
    if (is->quit)
      return -1;

    is->video_tid = SDL_CreateThread(video_thread, "VideoThread", is);
  }

  return 0;
}

// ============================================================================
//  Decode thread
// ============================================================================

static int decode_thread(void *arg) {
  SimpleFFPlayer *is = (SimpleFFPlayer *)arg;
  AVFormatContext *pFormatCtx = NULL;
  AVPacket pkt;
  int video_index = -1, audio_index = -1;
  unsigned i;

  if (avformat_open_input(&pFormatCtx, is->filename, NULL, NULL) != 0)
    return -1;
  is->pFormatCtx = pFormatCtx;
  if (avformat_find_stream_info(pFormatCtx, NULL) < 0)
    return -1;

  av_dump_format(pFormatCtx, 0, is->filename, 0);
  for (i = 0; i < pFormatCtx->nb_streams; i++) {
    if (pFormatCtx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO &&
        video_index < 0)
      video_index = i;
    if (pFormatCtx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_AUDIO &&
        audio_index < 0)
      audio_index = i;
  }

  if (audio_index >= 0)
    stream_component_open(is, audio_index);
  if (video_index >= 0)
    stream_component_open(is, video_index);
  if (is->videoStream < 0 && is->audioStream < 0)
    return -1;

  for (;;) {
    if (is->quit)
      break;
    if (is->audioq.size > MAX_AUDIOQ_SIZE ||
        is->videoq.size > MAX_VIDEOQ_SIZE) {
      SDL_Delay(10);
      continue;
    }
    if (av_read_frame(pFormatCtx, &pkt) < 0) {
      if (pFormatCtx->pb && pFormatCtx->pb->error == 0) {
        SDL_Delay(100);
        continue;
      } else
        break;
    }

    if (pkt.stream_index == is->videoStream)
      packet_queue_put(&is->videoq, &pkt);
    else if (pkt.stream_index == is->audioStream)
      packet_queue_put(&is->audioq, &pkt);
    else
      av_packet_unref(&pkt);
  }

  SDL_Event event;
  event.type = FF_QUIT_EVENT;
  event.user.data1 = is;
  SDL_PushEvent(&event);
  return 0;
}
// ============================================================================
//  Public API
// ============================================================================

SimpleFFPlayer *ffplayer_create(SDL_Renderer *renderer) {
  SimpleFFPlayer *is = av_mallocz(sizeof(SimpleFFPlayer));
  if (!is)
    return NULL;

  is->renderer = renderer;
  is->pictq_mutex = SDL_CreateMutex();
  is->pictq_cond = SDL_CreateCond();
  is->av_sync_type = DEFAULT_AV_SYNC_TYPE;
  is->audio_diff_avg_coef = exp(log(0.01) / AUDIO_DIFF_AVG_NB);
  is->audio_diff_threshold =
      2.0 * SDL_AUDIO_BUFFER_SIZE /
      ((is->audio_st && is->audio_st->codecpar->sample_rate)
           ? (double)is->audio_st->codecpar->sample_rate
           : 48000.0);

  return is;
}

int ffplayer_open(SimpleFFPlayer *is, const char *filename) {
  snprintf(is->filename, sizeof(is->filename), "%s", filename);
  is->parse_tid = SDL_CreateThread(decode_thread, "DecodeThread", is);
  if (!is->parse_tid) {
    fprintf(stderr, "Could not create decode thread\n");
    return -1;
  }
  return 0;
}

int ffplayer_play(SimpleFFPlayer *is) {
  schedule_refresh(is, 40);
  return 0;
}

// ---------------------------------------------------------------------------
//  Event handling
// ---------------------------------------------------------------------------

void ffplayer_handle_event(SimpleFFPlayer *is, const SDL_Event *event) {
  switch (event->type) {
  case FF_ALLOC_EVENT:
    alloc_picture(event->user.data1);
    break;
  case FF_REFRESH_EVENT:
    video_refresh_timer(event->user.data1);
    break;
  case FF_RESIZE_EVENT:
    setup_renderer(event->user.data1);
    break;
  case FF_QUIT_EVENT:
    is->quit = 1;
    if (is->audioq.cond)
      SDL_CondSignal(is->audioq.cond);
    if (is->videoq.cond)
      SDL_CondSignal(is->videoq.cond);
    SDL_CondSignal(is->pictq_cond);
    break;
  default:
    break;
  }
}

// ---------------------------------------------------------------------------
//  Cleanup
// ---------------------------------------------------------------------------

void ffplayer_destroy(SimpleFFPlayer *is) {
  if (!is)
    return;

  is->quit = 1;
  SDL_CondSignal(is->pictq_cond);

  if (is->audioq.mutex)
    SDL_DestroyMutex(is->audioq.mutex);
  if (is->audioq.cond)
    SDL_DestroyCond(is->audioq.cond);
  if (is->videoq.mutex)
    SDL_DestroyMutex(is->videoq.mutex);
  if (is->videoq.cond)
    SDL_DestroyCond(is->videoq.cond);
  if (is->pictq_mutex)
    SDL_DestroyMutex(is->pictq_mutex);
  if (is->pictq_cond)
    SDL_DestroyCond(is->pictq_cond);

  if (is->swr_ctx)
    swr_free(&is->swr_ctx);
  if (is->sws_ctx)
    sws_freeContext(is->sws_ctx);
  if (is->texture)
    SDL_DestroyTexture(is->texture);

  if (is->video_ctx)
    avcodec_free_context(&is->video_ctx);
  if (is->audio_ctx)
    avcodec_free_context(&is->audio_ctx);
  if (is->pFormatCtx)
    avformat_close_input(&is->pFormatCtx);

  av_free(is);
}

SDL_Texture *ffplayer_get_texture(SimpleFFPlayer *p) { return p->texture; }
