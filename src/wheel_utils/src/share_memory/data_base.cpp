/*=========== ***doc description @ yyp*** ===========
This is part of Nabo (Naughty Boy, 小炮), an open project for the control of biped robot, 
Copyright (C) 2024 YYP, Shanghai Jiao Tong University, under MIT License.
Feel free to use in any purpose, and cite Nabo or 小炮 in any style, to contribut to the advancement of the community.
<https://github.com/tryingfly/nabo>
<https://www.zhihu.com/column/c_1746480685987373057>

对于不连续数据结构, 继承baseStruct, 手动处理数据结构
=====================================================*/
#include "share_memory/data_base.h"
#include <sstream>

namespace Data
{
	using namespace std;
	void baseDataStruct::data2buf(char *buf)
	{
		int idx = 0;
		for (size_t i = 0; i < datas.size(); i++)
		{
			memcpy(buf + idx, datas[i], sizes[i]);
			idx += sizes[i];
		}
	}
	void baseDataStruct::buf2data(char *buf)
	{
		int idx = 0;
		for (size_t i = 0; i < datas.size(); i++)
		{
			memcpy(datas[i], buf + idx, sizes[i]);
			idx += sizes[i];
		}
	}
	int baseDataStruct::calSize(const int &mark)
	{ // mark可以随便写, 仅用于输出报错, 因此别重复
		if (datas.size() != sizes.size())
		{
			stringstream ss;
			ss << "某继承类的datas.size != sizes.size！调用mark=" << mark;
			throw runtime_error(ss.str());
		}
		dataSizePrivate = 0;
		for (size_t i = 0; i < sizes.size(); i++)
		{
			dataSizePrivate += sizes[i];
		}
		return dataSizePrivate;
	}

} // namespace
