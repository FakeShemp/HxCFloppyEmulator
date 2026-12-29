// Helpers shared with the CT Raw decoder
uint32_t ipfd_be32(const uint8_t * p);
int ipfd_check_header_crc(const uint8_t * rec, uint32_t size);
HXCFE_SIDE * ipfd_alloc_side(uint32_t tracklen);
HXCFE_SIDE * ipfd_unformatted_side(uint8_t fill);

int IPF_decoder_IsValidFile(HXCFE_IMGLDR * imgldr_ctx, char * path);
int IPF_decoder_Load_DiskFile(HXCFE_IMGLDR * imgldr_ctx, HXCFE_FLOPPY * floppydisk, char * imgfile);
