import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/arya_fadhilah/asv_ws/install/semantic_segmentation_node'
