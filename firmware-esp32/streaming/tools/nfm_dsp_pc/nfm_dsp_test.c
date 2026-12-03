/* nfm_dsp_test.c - PC test of nfm_dsp + minimp3: MP3 in, 8 kHz int16 raw out
 * (14-bit values), exactly the samples the ESP would send.
 *   cc -O2 -I. -I<minimp3> nfm_dsp_test.c nfm_dsp.c -lm -o nfm_dsp_test
 *   ./nfm_dsp_test in.mp3 out.raw [drive_db] */
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"
#include "nfm_dsp.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

int main(int argc, char **argv)
{
  if (argc < 3) { fprintf(stderr, "usage: %s in.mp3 out.raw [drive_db]\n", argv[0]); return 1; }
  FILE *f = fopen(argv[1], "rb"); if (!f) return 2;
  fseek(f, 0, SEEK_END); long sz = ftell(f); fseek(f, 0, SEEK_SET);
  uint8_t *mp3 = malloc(sz); fread(mp3, 1, sz, f); fclose(f);
  FILE *o = fopen(argv[2], "wb");
  float drive = argc > 3 ? atof(argv[3]) : 6.0f;
  static mp3dec_t dec; mp3dec_init(&dec);
  mp3dec_frame_info_t fi;
  static int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME], mono[1152], out[1152];
  nfm_dsp_t d; int inited = 0; long pos = 0, nout = 0, nin = 0;
  clock_t c0 = clock();
  while (pos < sz) {
    int ns = mp3dec_decode_frame(&dec, mp3 + pos, (int)(sz - pos), pcm, &fi);
    if (!fi.frame_bytes) break;
    pos += fi.frame_bytes;
    if (!ns) continue;
    if (!inited) {
      if (nfm_dsp_init(&d, fi.hz, drive)) { fprintf(stderr, "init %d Hz failed\n", fi.hz); return 3; }
      fprintf(stderr, "%d Hz %d ch, %d kbps, L=%d\n", fi.hz, fi.channels, fi.bitrate_kbps, d.L);
      inited = 1;
    }
    for (int i = 0; i < ns; i++)
      mono[i] = fi.channels == 2 ? (int16_t)((pcm[2 * i] + pcm[2 * i + 1]) / 2) : pcm[i];
    nin += ns;
    int k = nfm_dsp_run(&d, mono, ns, out, 1152);
    fwrite(out, 2, k, o); nout += k;
  }
  fclose(o);
  fprintf(stderr, "in %ld samples, out %ld (%.2f s), %.2f s CPU\n", nin, nout, nout / 8000.0,
          (double)(clock() - c0) / CLOCKS_PER_SEC);
  return 0;
}
