/*
//
// Copyright (C) 2006-2026 Jean-François DEL NERO
//
// This file is part of the HxCFloppyEmulator library
//
// HxCFloppyEmulator may be used and distributed without restriction provided
// that this copyright statement is not removed from the file and that any
// derivative work contains the original copyright notice and the associated
// disclaimer.
//
// HxCFloppyEmulator is free software; you can redistribute it
// and/or modify  it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// HxCFloppyEmulator is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
//   See the GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with HxCFloppyEmulator; if not, write to the Free Software
// Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
//
*/
///////////////////////////////////////////////////////////////////////////////////
//-------------------------------------------------------------------------------//
//-------------------------------------------------------------------------------//
//-----------H----H--X----X-----CCCCC----22222----0000-----0000------11----------//
//----------H----H----X-X-----C--------------2---0----0---0----0--1--1-----------//
//---------HHHHHH-----X------C----------22222---0----0---0----0-----1------------//
//--------H----H----X--X----C----------2-------0----0---0----0-----1-------------//
//-------H----H---X-----X---CCCCC-----222222----0000-----0000----1111------------//
//-------------------------------------------------------------------------------//
//----------------------------------------------------- http://hxc2001.free.fr --//
///////////////////////////////////////////////////////////////////////////////////
// File : ctraw_decoder.c
// Contains: CT Raw floppy image decoder
//
// Assisted-by: Claude Opus 5.6
//
// Change History (most recent first):
///////////////////////////////////////////////////////////////////////////////////

/*
CT Raw format, as deduced from the analysis of existing dumps.
All the fields are big endian unless specified otherwise. CRC : standard CRC-32.

File : "CAPS" record, then one "DATA" record + one "TRCK" record per track.
Record header : type (4 chars), size (header included), CRC (computed with the CRC field set to 0).

"DATA" : payload size, payload size in bits, payload CRC (always 0 : not set), data ID.
         The payload follows the record and isn't included in the record size.
"TRCK" : 0, cylinder, head, data ID.

DATA payload : timing block size, cells block size, timing block, cells block.

Block : "PACK", unpacked size, unpacked data CRC, packed size, packed data CRC,
        header CRC (computed with this field set to 0), packed data.

Cells block (packed) :
	Number of revolutions (8 bits), size of each revolution in bytes (16 bits each),
	first revolution (stored), then the next revolutions as a list of 16-bit commands :
	bit 15 = 0 : bits 14-0  : number of bytes to copy from the packed data.
	bit 15 = 1 : bits 14-12 : right shift (bits), bits 11-0 : length (bytes),
	             followed by a 16-bit byte offset : copy from the first revolution.
	The unpacked data are the concatenated revolutions.

Timing block (packed) :
	LZ77 like. Both the packed and unpacked data are processed from the end to the beginning.
	The unpacked data are 32-bit values. Control byte (stored after its operands) :
	bits 1-0 = 0 : bits 7-4 : number of literals - 1. (bits 3-2 : always 0, 8-bit literals)
	bits 1-0 = 1 : bits 7-2 : length - 1. Operand : distance - 1 (8 bits)
	bits 1-0 = 2 : bits 7-2 : length - 1. Operand : distance (16 bits little endian)
	bits 1-0 = 3 : bits 7-2 : length bits 13-8. Operands : distance (16 bits little endian),
	               length bits 7-0.
	The meaning of the first value is unknown (often 1). Each following value is the
	duration of 8 cells. The time unit depends on the dump.
*/

#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#include "types.h"

#include "internal_libhxcfe.h"
#include "libhxcfe.h"

#include "floppy_loader.h"
#include "floppy_utils.h"

#include "ipf_decoder.h"
#include "ctraw_decoder.h"

#include "libhxcadaptor.h"

#include "../../tracks/std_crc32.h"

#define CTR_REC_CAPS            0x43415053 // "CAPS"
#define CTR_REC_DATA            0x44415441 // "DATA"
#define CTR_REC_TRCK            0x5452434B // "TRCK"
#define CTR_BLK_PACK            0x5041434B // "PACK"

#define CTR_RECORD_HEADER_SIZE  12
#define CTR_DATA_RECORD_SIZE    28
#define CTR_TRCK_RECORD_SIZE    28
#define CTR_PACK_HEADER_SIZE    24

#define CTR_MAX_CYLINDERS       256
#define CTR_MAX_SIDES           2
#define CTR_MAX_UNPACKED_SIZE   (32*1024*1024)

#define CTR_RPM                 300
#define CTR_INDEX_POSITION      0
#define CTR_INDEX_DURATION      2000

// The timing values are only a few time units long : average them to remove the quantization noise.
#define CTR_TIMING_WINDOW       64
// Bitrate variation (+/- 1/1000) under which the track bitrate is considered as constant.
#define CTR_TIMING_THRESHOLD    30

typedef struct ctr_data_
{
	uint32_t id;
	uint32_t offset;
	uint32_t size;
}ctr_data;

typedef struct ctr_block_
{
	const uint8_t * packed;
	uint32_t packed_size;
	uint32_t unpacked_size;
	uint32_t unpacked_crc;
}ctr_block;

typedef struct ctr_track_
{
	uint8_t *  cells;          // All revolutions
	uint32_t   rev_size;       // First revolution size (bytes)

	uint32_t * timing;
	uint32_t   timing_cnt;
}ctr_track;

static uint32_t ctr_be16(const uint8_t * p)
{
	return ((uint32_t)p[0]<<8) | (uint32_t)p[1];
}

static int ctr_get_block(const uint8_t * buf, uint32_t size, ctr_block * blk)
{
	uint8_t hdr[CTR_PACK_HEADER_SIZE];

	if(size < CTR_PACK_HEADER_SIZE || ipfd_be32(buf) != CTR_BLK_PACK)
		return 0;

	memcpy(hdr, buf, CTR_PACK_HEADER_SIZE);
	memset(&hdr[20], 0, 4);
	if(std_crc32(0x00000000, hdr, CTR_PACK_HEADER_SIZE) != ipfd_be32(buf + 20))
		return 0;

	blk->unpacked_size = ipfd_be32(buf + 4);
	blk->unpacked_crc = ipfd_be32(buf + 8);
	blk->packed_size = ipfd_be32(buf + 12);
	blk->packed = buf + CTR_PACK_HEADER_SIZE;

	if(blk->packed_size > size - CTR_PACK_HEADER_SIZE || blk->unpacked_size > CTR_MAX_UNPACKED_SIZE)
		return 0;

	return std_crc32(0x00000000, blk->packed, blk->packed_size) == ipfd_be32(buf + 16);
}

static uint8_t * ctr_unpack_cells(ctr_block * blk, uint32_t * rev_size)
{
	const uint8_t * in;
	uint8_t * out;
	uint32_t nbrev, rev, total, pos, outpos, revend, size0, cmd, len, src, shift, i, val;

	in = blk->packed;

	if(!blk->packed_size || !in[0])
		return NULL;

	nbrev = in[0];
	pos = 1 + (nbrev * 2);
	if(blk->packed_size < pos)
		return NULL;

	total = 0;
	for(rev = 0; rev < nbrev; rev++)
		total += ctr_be16(&in[1 + (rev * 2)]);

	size0 = ctr_be16(&in[1]);

	if(!size0 || total != blk->unpacked_size || size0 > blk->packed_size - pos)
		return NULL;

	out = malloc(total);
	if(!out)
		return NULL;

	memcpy(out, &in[pos], size0);
	pos += size0;
	outpos = size0;

	for(rev = 1; rev < nbrev; rev++)
	{
		revend = outpos + ctr_be16(&in[1 + (rev * 2)]);

		while(outpos < revend)
		{
			if(blk->packed_size - pos < 2)
				goto error;

			cmd = ctr_be16(&in[pos]);
			pos += 2;

			if(cmd & 0x8000)
			{
				if(blk->packed_size - pos < 2)
					goto error;

				src = ctr_be16(&in[pos]);
				pos += 2;

				shift = (cmd >> 12) & 7;
				len = cmd & 0xFFF;

				if(!len || len > revend - outpos || src + len > size0)
					goto error;

				for(i = 0; i < len; i++)
				{
					val = out[src + i];
					if(shift)
					{
						val <<= 8;
						if(src + i + 1 < size0)
							val |= out[src + i + 1];
						val >>= shift;
					}
					out[outpos++] = (uint8_t)val;
				}
			}
			else
			{
				len = cmd;

				if(!len || len > revend - outpos || len > blk->packed_size - pos)
					goto error;

				memcpy(&out[outpos], &in[pos], len);
				pos += len;
				outpos += len;
			}
		}
	}

	if(std_crc32(0x00000000, out, total) != blk->unpacked_crc)
		goto error;

	*rev_size = size0;

	return out;

error:
	free(out);
	return NULL;
}

static uint32_t * ctr_unpack_timing(ctr_block * blk, uint32_t * count)
{
	const uint8_t * in;
	uint8_t tmp[4];
	uint32_t * out;
	uint32_t nb, pos, outpos, ctrl, type, len, dist, crc, i;

	in = blk->packed;
	pos = blk->packed_size;
	nb = blk->unpacked_size / 4;

	if(!nb || (blk->unpacked_size & 3))
		return NULL;

	out = malloc(nb * sizeof(uint32_t));
	if(!out)
		return NULL;

	outpos = nb;
	while(pos)
	{
		ctrl = in[--pos];
		type = ctrl & 3;

		if(!type)
		{
			len = (ctrl >> 4) + 1;

			// Unknown literal format or overflow
			if((ctrl & 0x0C) || len > pos || len > outpos)
				goto error;

			while(len--)
				out[--outpos] = in[--pos];
		}
		else
		{
			if(type > pos)
				goto error;

			pos -= type;
			len = (ctrl >> 2) + 1;

			if(type == 1)
				dist = (uint32_t)in[pos] + 1;
			else
				dist = in[pos] | ((uint32_t)in[pos + 1] << 8);

			if(type == 3)
				len = ((ctrl >> 2) << 8) | in[pos + 2];

			if(!dist || dist > nb - outpos || len > outpos)
				goto error;

			while(len--)
			{
				outpos--;
				out[outpos] = out[outpos + dist];
			}
		}
	}

	if(outpos)
		goto error;

	crc = 0x00000000;
	for(i = 0; i < nb; i++)
	{
		tmp[0] = (uint8_t)(out[i] >> 24);
		tmp[1] = (uint8_t)(out[i] >> 16);
		tmp[2] = (uint8_t)(out[i] >> 8);
		tmp[3] = (uint8_t)out[i];
		crc = std_crc32(crc, tmp, 4);
	}

	if(crc != blk->unpacked_crc)
		goto error;

	*count = nb;

	return out;

error:
	free(out);
	return NULL;
}

static void ctr_free_track(ctr_track * trk)
{
	free(trk->cells);
	free(trk->timing);
	memset(trk, 0, sizeof(ctr_track));
}

static int ctr_decode_track(HXCFE * hxcfe, const uint8_t * buf, uint32_t size, ctr_track * trk)
{
	ctr_block timing, cells;
	uint32_t timing_size, cells_size;

	memset(trk, 0, sizeof(ctr_track));

	if(size < 8)
		return 0;

	timing_size = ipfd_be32(buf);
	cells_size = ipfd_be32(buf + 4);

	if(timing_size > size - 8 || cells_size > size - 8 - timing_size)
		return 0;

	if(!ctr_get_block(buf + 8 + timing_size, cells_size, &cells))
		return 0;

	trk->cells = ctr_unpack_cells(&cells, &trk->rev_size);
	if(!trk->cells)
		return 0;

	// The track is still usable without the timing.
	if(ctr_get_block(buf + 8, timing_size, &timing))
		trk->timing = ctr_unpack_timing(&timing, &trk->timing_cnt);

	if(!trk->timing)
		hxcfe->hxc_printf(MSG_WARNING,"CT Raw Loader : Bad timing data ! Constant bitrate used.");

	return 1;
}

// Set the bitrate of each cells byte. Return 0 on memory allocation error.
static int ctr_set_timing(HXCFE * hxcfe, HXCFE_SIDE * side, ctr_track * trk)
{
	const uint32_t * t;
	uint32_t cnt, i, idx, nbbytes, first, last, minrate, maxrate;
	uint64_t total, sum;
	uint32_t * rates;

	if(!trk->timing || trk->timing_cnt < CTR_TIMING_WINDOW + 3)
		return 1;

	// Skip the first value and the incomplete values around the index.
	t = &trk->timing[2];
	cnt = trk->timing_cnt - 3;
	nbbytes = trk->rev_size;

	// The timing of some dumps only covers a part of the track.
	if(cnt < nbbytes - (nbbytes / 10) || cnt > nbbytes + (nbbytes / 10))
	{
		hxcfe->hxc_printf(MSG_DEBUG,"CT Raw Loader : %d timing values for %d bytes : Constant bitrate used.",cnt,nbbytes);
		return 1;
	}

	total = 0;
	for(i = 0; i < cnt; i++)
		total += t[i];

	rates = malloc(nbbytes * sizeof(uint32_t));
	if(!rates)
		return 0;

	first = 0;
	last = 0;
	sum = 0;
	minrate = 0xFFFFFFFF;
	maxrate = 0;

	for(i = 0; i < nbbytes; i++)
	{
		// Values window : [first,last[
		idx = i < cnt ? i : cnt - 1;

		while(last < cnt && last < idx + (CTR_TIMING_WINDOW / 2))
			sum += t[last++];

		while(first + (CTR_TIMING_WINDOW / 2) < idx)
			sum -= t[first++];

		if(!sum)
		{
			free(rates);
			return 1;
		}

		// track bitrate * (average duration / local duration)
		rates[i] = (uint32_t)( ( (double)side->bitrate * (double)total * (double)(last - first) ) / ( (double)sum * (double)cnt ) );

		if(rates[i] < minrate)
			minrate = rates[i];

		if(rates[i] > maxrate)
			maxrate = rates[i];
	}

	hxcfe->hxc_printf(MSG_DEBUG,"CT Raw Loader : Bitrate %d (%d - %d)",side->bitrate,minrate,maxrate);

	if( (uint64_t)(maxrate - minrate) * 1000 < (uint64_t)side->bitrate * CTR_TIMING_THRESHOLD * 2 )
	{
		free(rates);
		return 1;
	}

	side->timingbuffer = rates;
	side->bitrate = VARIABLEBITRATE;

	return 1;
}

static HXCFE_SIDE * ctr_build_side(HXCFE * hxcfe, ctr_track * trk)
{
	HXCFE_SIDE * side;

	side = ipfd_alloc_side(trk->rev_size * 8);
	if(!side)
		return NULL;

	memcpy(side->databuffer, trk->cells, trk->rev_size);

	side->bitrate = ((CTR_RPM / 60) * side->tracklen) >> 1;

	if(!ctr_set_timing(hxcfe, side, trk))
	{
		hxcfe_freeSide(NULL, side);
		return NULL;
	}

	return side;
}

// The "CAPS" record is followed by a "DATA" record. ("INFO" record in the IPF files)
int CTRAW_decoder_IsValidFile(HXCFE_IMGLDR * imgldr_ctx, char * path)
{
	FILE * f;
	uint8_t hdr[CTR_RECORD_HEADER_SIZE * 2];
	int ret;

	ret = HXCFE_BADFILE;

	f = hxc_fopen(path, "rb");
	if(!f)
		return HXCFE_ACCESSERROR;

	if(hxc_fread(hdr, sizeof(hdr), f) == 1)
	{
		if( ipfd_be32(hdr) == CTR_REC_CAPS && ipfd_be32(&hdr[4]) == CTR_RECORD_HEADER_SIZE &&
			ipfd_be32(&hdr[CTR_RECORD_HEADER_SIZE]) == CTR_REC_DATA )
			ret = HXCFE_VALIDFILE;
	}

	hxc_fclose(f);

	return ret;
}

int CTRAW_decoder_Load_DiskFile(HXCFE_IMGLDR * imgldr_ctx, HXCFE_FLOPPY * floppydisk, char * imgfile)
{
	HXCFE * hxcfe;
	FILE * f;
	uint8_t * file;
	const uint8_t * rec;
	uint32_t filesize, pos, recsize, rectype, datasize, cyl, head, id, i, j, k;
	uint32_t nbdata, nbcyl, nbsides, nbbad;
	ctr_data * datas;
	ctr_data * tmp;
	ctr_data tracks[CTR_MAX_CYLINDERS][CTR_MAX_SIDES];
	ctr_track trk;
	HXCFE_SIDE * side;
	int ret;

	hxcfe = imgldr_ctx->hxcfe;

	hxcfe->hxc_printf(MSG_DEBUG,"CTRAW_decoder_Load_DiskFile %s",imgfile);

	datas = NULL;
	nbdata = 0;
	nbcyl = 0;
	nbsides = 0;
	nbbad = 0;
	memset(tracks, 0, sizeof(tracks));

	f = hxc_fopen(imgfile, "rb");
	if(!f)
	{
		hxcfe->hxc_printf(MSG_ERROR,"Cannot open %s !",imgfile);
		return HXCFE_ACCESSERROR;
	}

	filesize = hxc_fgetsize(f);
	if(filesize < CTR_RECORD_HEADER_SIZE)
	{
		hxc_fclose(f);
		return HXCFE_BADFILE;
	}

	file = malloc(filesize);
	if(!file)
	{
		hxc_fclose(f);
		return HXCFE_INTERNALERROR;
	}

	if(hxc_fread(file, filesize, f) != 1)
	{
		hxcfe->hxc_printf(MSG_ERROR,"Error while loading %s !",imgfile);
		hxc_fclose(f);
		free(file);
		return HXCFE_ACCESSERROR;
	}

	hxc_fclose(f);

	ret = HXCFE_BADFILE;

	// Records scan. The tracks found before an error are kept.
	pos = 0;
	while(pos < filesize)
	{
		rec = &file[pos];

		if(filesize - pos < CTR_RECORD_HEADER_SIZE)
		{
			hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Truncated record at offset 0x%X",pos);
			break;
		}

		rectype = ipfd_be32(rec);
		recsize = ipfd_be32(rec + 4);

		if(recsize < CTR_RECORD_HEADER_SIZE || recsize > filesize - pos || !ipfd_check_header_crc(rec, recsize))
		{
			hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Bad record at offset 0x%X",pos);
			break;
		}

		pos += recsize;

		if(rectype == CTR_REC_DATA && recsize >= CTR_DATA_RECORD_SIZE)
		{
			datasize = ipfd_be32(rec + 12);
			if(datasize > filesize - pos)
			{
				hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Truncated data at offset 0x%X",pos);
				break;
			}

			tmp = realloc(datas, sizeof(ctr_data) * (nbdata + 1));
			if(!tmp)
				goto alloc_error;

			datas = tmp;
			datas[nbdata].id = ipfd_be32(rec + 24);
			datas[nbdata].offset = pos;
			datas[nbdata].size = datasize;
			nbdata++;

			pos += datasize;
		}
		else if(rectype == CTR_REC_TRCK && recsize >= CTR_TRCK_RECORD_SIZE)
		{
			cyl = ipfd_be32(rec + 16);
			head = ipfd_be32(rec + 20);
			id = ipfd_be32(rec + 24);

			if(cyl >= CTR_MAX_CYLINDERS || head >= CTR_MAX_SIDES)
			{
				hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Unsupported track %d:%d !",cyl,head);
				continue;
			}

			for(k = nbdata; k > 0; k--)
			{
				if(datas[k - 1].id == id)
				{
					tracks[cyl][head] = datas[k - 1];

					if(cyl >= nbcyl)
						nbcyl = cyl + 1;

					if(head >= nbsides)
						nbsides = head + 1;

					break;
				}
			}
		}
	}

	if(!nbcyl)
	{
		hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : No track in this file !");
		goto done;
	}

	floppydisk->floppySectorPerTrack = 0;
	floppydisk->floppyNumberOfSide = nbsides;
	floppydisk->floppyNumberOfTrack = nbcyl;
	floppydisk->floppyBitRate = 250000;
	floppydisk->floppyiftype = AMIGA_DD_FLOPPYMODE;

	floppydisk->tracks = (HXCFE_CYLINDER**)calloc(nbcyl, sizeof(HXCFE_CYLINDER*));
	if(!floppydisk->tracks)
		goto alloc_error;

	for(i = 0; i < nbcyl; i++)
	{
		floppydisk->tracks[i] = allocCylinderEntry(CTR_RPM, nbsides);
		if(!floppydisk->tracks[i])
			goto alloc_error;
	}

	for(i = 0; i < nbcyl; i++)
	{
		for(j = 0; j < nbsides; j++)
		{
			hxcfe_imgCallProgressCallback(imgldr_ctx, (i * nbsides) + j, nbcyl * nbsides);

			if(!tracks[i][j].offset)
			{
				hxcfe->hxc_printf(MSG_DEBUG,"CT Raw Loader : Track %d:%d not present",i,j);
				side = ipfd_unformatted_side(0x11);
			}
			else if(ctr_decode_track(hxcfe, &file[tracks[i][j].offset], tracks[i][j].size, &trk))
			{
				hxcfe->hxc_printf(MSG_DEBUG,"CT Raw Loader : Track %d:%d : %d cells",i,j,trk.rev_size * 8);
				side = ctr_build_side(hxcfe, &trk);
				ctr_free_track(&trk);
			}
			else
			{
				hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Track %d:%d decoding error : random track",i,j);
				side = ipfd_unformatted_side(0x11);
				nbbad++;
			}

			if(!side)
				goto alloc_error;

			floppydisk->tracks[i]->sides[j] = side;

			fillindex(CTR_INDEX_POSITION, side, CTR_INDEX_DURATION, TRUE, 0);
		}
	}

	hxcfe->hxc_printf(MSG_INFO_1,"CT Raw Loader : %d cylinder(s), %d side(s) loaded, %d bad track(s).",nbcyl,nbsides,nbbad);

	ret = HXCFE_NOERROR;

done:
	free(datas);
	free(file);

	return ret;

alloc_error:
	hxcfe->hxc_printf(MSG_ERROR,"CT Raw Loader : Memory allocation error !");

	free(datas);
	free(file);

	hxcfe_freeFloppy(hxcfe, floppydisk);

	return HXCFE_INTERNALERROR;
}
